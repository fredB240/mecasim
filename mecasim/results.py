"""Post-traitement : grandeurs cinématiques, efforts, énergies, export CSV."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .dynamics import Dynamics
from .model import Mechanism, JOINT_TYPES
from .solver import Solver, Trajectory, cross

AXIAL = ("pivot", "glissiere", "pivot_glissant", "helicoidale")
COMP = "xyz"


@dataclass
class Series:
    key: str
    group: str          # ex. « Pièces / Bielle »
    label: str          # ex. « vitesse du CdG vx »
    unit: str
    data: np.ndarray

    @property
    def title(self):
        return f"{self.group.split(' / ')[-1]} – {self.label} ({self.unit})"


@dataclass
class Results:
    t: np.ndarray
    series: dict = field(default_factory=dict)
    torsors: dict = field(default_factory=dict)      # liaison -> (nt, 6) dans le repère de liaison
    traj_points: dict = field(default_factory=dict)  # point suivi -> (nt, 3) m
    vel_points: dict = field(default_factory=dict)   # point suivi -> (nt, 3) m/s
    mode: str = ""
    warnings: list = field(default_factory=list)

    def add(self, key, group, label, unit, data):
        self.series[key] = Series(key, group, label, unit, np.asarray(data, float))

    def groups(self):
        out = {}
        for s in self.series.values():
            out.setdefault(s.group, []).append(s)
        return out

    def export_csv(self, path, keys=None, sep=";", decimal=","):
        keys = list(self.series) if keys is None else keys
        cols = [self.series[k] for k in keys]
        head = ["t (s)"] + [c.title for c in cols]
        with open(path, "w", encoding="utf-8-sig", newline="") as f:
            f.write(sep.join(head) + "\n")
            for i, t in enumerate(self.t):
                vals = [t] + [c.data[i] for c in cols]
                f.write(sep.join(f"{v:.9g}".replace(".", decimal) for v in vals) + "\n")


def joint_torsor(dyn: Dynamics, j, rows, lam, J):
    """Torseur de l'action de la pièce i sur la pièce j, au centre de liaison, dans le repère de liaison."""
    s = dyn.s
    B = dyn.mech.bodies
    Pi, Pj, si, sj, Ai, Aj = s._frames(j)
    if len(rows) == 0:
        return np.zeros(6)
    gen = -(J[rows].T @ lam[rows])          # efforts généralisés de liaison sur toutes les pièces
    if j.bj in s.col:
        c = s.col[j.bj]
        F, MG = gen[c:c + 3], gen[c + 3:c + 6]
        MP = MG + cross(B[j.bj].r - Pj, F)
    else:                                   # pièce j fixe : on passe par la pièce i
        c = s.col[j.bi]
        Fi, MGi = gen[c:c + 3], gen[c + 3:c + 6]
        F = -Fi
        MP = -(MGi + cross(B[j.bi].r - Pj, Fi))
    return np.concatenate([Ai.T @ F, Ai.T @ MP])


def compute(mech: Mechanism, traj: Trajectory, inertia=True, progress=None) -> Results:
    s = Solver(mech)
    dyn = Dynamics(s)
    nt = len(traj.t)
    res = Results(traj.t.copy())
    dynamic = traj.kind == "dynamique"
    res.mode = ("Dynamique directe" if dynamic else
                ("Cinématique + dynamique inverse" if inertia else "Cinématique + statique (quasi-statique)"))
    free = s.free
    B = mech.bodies
    nb = len(B)
    # tampons
    G = np.zeros((nt, nb, 3)); VG = np.zeros((nt, nb, 3)); AG = np.zeros((nt, nb, 3))
    W = np.zeros((nt, nb, 3)); WD = np.zeros((nt, nb, 3))
    P = {p.name: np.zeros((nt, 3)) for p in mech.points}
    VP = {p.name: np.zeros((nt, 3)) for p in mech.points}
    AP = {p.name: np.zeros((nt, 3)) for p in mech.points}
    jq = {j.name: np.zeros((nt, 4)) for j in mech.joints if j.jtype in AXIAL}
    tors = {j.name: np.zeros((nt, 6)) for j in mech.joints}
    mot = {j.name: np.zeros((nt, 3)) for j in mech.joints if j.motor}   # position / effort / vitesse
    fri = {j.name: np.zeros((nt, 4)) for j in mech.joints if j.friction}  # C, ω, F, v
    cpl = {c.name: np.zeros(nt) for c in mech.couplings}
    spr = {e.name: np.zeros((nt, 2)) for e in mech.springs}
    En = np.zeros((nt, 3))
    resid = np.zeros(nt)
    for i, t in enumerate(traj.t):
        for k, b in enumerate(B):
            b.R, b.r = traj.R[i, k].copy(), traj.r[i, k].copy()
        if i == 0:
            s.theta = {k: s._raw_angle(j) for k, j in enumerate(mech.joints)}
            s.init_refs()
        else:
            s._commit_angles()
        Phi, J, info, nu = s.constraints(t)
        if dynamic:
            v = traj.v[i]
            a, lam, info, J = dyn.forward_acc(t, v)
        else:
            v = dyn.velocities(t)
            a = dyn.accelerations(t, v)
            lam, info, J, resid[i] = dyn.inverse(t, v, a, inertia)
        for k in range(nb):
            G[i, k] = B[k].r
            VG[i, k], W[i, k] = dyn.body_vel(v, k)
            AG[i, k], WD[i, k] = dyn.body_vel(a, k)
        for p in mech.points:
            b = B[p.body]
            X = b.to_world(p.s)
            GP = X - b.r
            P[p.name][i] = X
            VP[p.name][i] = VG[i, p.body] + cross(W[i, p.body], GP)
            AP[p.name][i] = AG[i, p.body] + cross(WD[i, p.body], GP) + cross(W[i, p.body],
                                                                                   cross(W[i, p.body], GP))
        rows_by_joint = {}
        drow = {}
        for r, row in enumerate(info):
            if row.driver:
                drow[row.joint] = r
            else:
                rows_by_joint.setdefault(row.joint, []).append(r)
        for k, j in enumerate(mech.joints):
            Pi, Pj, si, sj, Ai, Aj = s._frames(j)
            z = Ai[:, 2]
            d = Pj - Pi
            wr = W[i, j.bj] - W[i, j.bi]
            vrel = dyn.point_vel(v, j.bj, Pj) - dyn.point_vel(v, j.bi, Pi)
            th, thd = s.theta[k], float(wr @ z)
            zz, zd = float(z @ d), float(cross(W[i, j.bi], z) @ d + z @ vrel)
            if j.name in jq:
                jq[j.name][i] = (th, thd, zz, zd)
            tors[j.name][i] = joint_torsor(dyn, j, rows_by_joint.get(k, []), lam, J)
            if j.motor:
                rate = thd if j.motor.dof == "rotation" else zd
                if j.motor.is_effort:
                    eff = j.motor.value(t)
                else:
                    eff = -lam[drow[k]] if k in drow else np.nan
                pos = th if j.motor.dof == "rotation" else zz
                mot[j.name][i] = (pos, eff, rate)
            if j.name in fri:
                fri[j.name][i] = dyn.fric_out.get(k, (0.0, thd, 0.0, zd))
        for r, row in enumerate(info):
            if row.coupling is not None and r < len(lam):
                cpl[mech.couplings[row.coupling].name][i] = -lam[r]
        for e in mech.springs:
            _, _, _, L, Ld, T = dyn.spring_state(e, v)
            spr[e.name][i] = (L, T)
        En[i] = dyn.energies(v)
        if progress and progress(i, nt) is False:
            break

    mm = 1e3
    for k in free:
        g = f"Pièces / {B[k].name}"
        for c in range(3):
            res.add(f"b{k}G{c}", g, f"position du CdG {COMP[c]}", "mm", G[:, k, c] * mm)
        for c in range(3):
            res.add(f"b{k}V{c}", g, f"vitesse du CdG v{COMP[c]}", "m/s", VG[:, k, c])
        res.add(f"b{k}Vn", g, "vitesse du CdG |v|", "m/s", np.linalg.norm(VG[:, k], axis=1))
        for c in range(3):
            res.add(f"b{k}A{c}", g, f"accélération du CdG a{COMP[c]}", "m/s²", AG[:, k, c])
        res.add(f"b{k}An", g, "accélération du CdG |a|", "m/s²", np.linalg.norm(AG[:, k], axis=1))
        for c in range(3):
            res.add(f"b{k}W{c}", g, f"vitesse angulaire ω{COMP[c]}", "rad/s", W[:, k, c])
        res.add(f"b{k}Wn", g, "vitesse angulaire |ω|", "rad/s", np.linalg.norm(W[:, k], axis=1))
        for c in range(3):
            res.add(f"b{k}WD{c}", g, f"accélération angulaire ω̇{COMP[c]}", "rad/s²", WD[:, k, c])
    for p in mech.points:
        g = f"Points suivis / {p.name}"
        for c in range(3):
            res.add(f"p{p.name}X{c}", g, f"position {COMP[c]}", "mm", P[p.name][:, c] * mm)
        for c in range(3):
            res.add(f"p{p.name}V{c}", g, f"vitesse v{COMP[c]}", "m/s", VP[p.name][:, c])
        res.add(f"p{p.name}Vn", g, "vitesse |v|", "m/s", np.linalg.norm(VP[p.name], axis=1))
        for c in range(3):
            res.add(f"p{p.name}A{c}", g, f"accélération a{COMP[c]}", "m/s²", AP[p.name][:, c])
        res.add(f"p{p.name}An", g, "accélération |a|", "m/s²", np.linalg.norm(AP[p.name], axis=1))
        res.traj_points[p.name] = P[p.name]
        res.vel_points[p.name] = VP[p.name]
    for j in mech.joints:
        g = f"Liaisons / {j.name}"
        if j.name in jq:
            q = jq[j.name]
            if j.jtype != "glissiere":
                res.add(f"j{j.name}th", g, "rotation relative θ", "°", np.degrees(q[:, 0]))
                res.add(f"j{j.name}thd", g, "vitesse de rotation relative", "rad/s", q[:, 1])
                res.add(f"j{j.name}thdd", g, "vitesse de rotation relative", "°/s", np.degrees(q[:, 1]))
                res.add(f"j{j.name}rpm", g, "vitesse de rotation relative", "tr/min", q[:, 1] * 30 / np.pi)
            if j.jtype != "pivot":
                res.add(f"j{j.name}z", g, "translation relative z", "mm", q[:, 2] * mm)
                res.add(f"j{j.name}zd", g, "vitesse de translation relative", "m/s", q[:, 3])
                res.add(f"j{j.name}zdm", g, "vitesse de translation relative", "mm/s", q[:, 3] * 1e3)
        T = tors[j.name]
        res.torsors[j.name] = T
        for c, (lab, u) in enumerate((("X", "N"), ("Y", "N"), ("Z", "N"), ("L", "N·m"), ("M", "N·m"), ("N", "N·m"))):
            res.add(f"j{j.name}T{c}", g, f"action {B[j.bi].name}→{B[j.bj].name} : {lab}", u, T[:, c])
        res.add(f"j{j.name}R", g, "résultante |R|", "N", np.linalg.norm(T[:, :3], axis=1))
        if j.motor:
            g2 = f"Moteurs / {j.name}"
            m = mot[j.name]
            mo = j.motor
            rot = mo.dof == "rotation"
            red = mo.red
            pos, eff, rate = m[:, 0], m[:, 1], m[:, 2]
            res.add(f"m{j.name}pos", g2, "position (sortie)" if red else "position", "°" if rot else "mm",
                    np.degrees(pos) if rot else pos * mm)
            if red:
                N, eta, Jm = float(red.get("N", 1.0)), float(red.get("eta", 1.0)) or 1.0, float(red.get("Jm", 0.0))
                wm = N * rate
                am = np.gradient(wm, res.t) if nt > 2 else np.zeros(nt)
                if mo.is_effort:
                    Cm = eff
                    Cs = (Cm - Jm * am) * N * np.where(Cm * rate >= 0, eta, 1 / eta)
                else:
                    Cs = eff
                    Cm = np.where(Cs * rate >= 0, Cs / (N * eta), Cs * eta / N) + Jm * am
                g3 = f"Moteurs / {j.name} / côté moteur"
                res.add(f"m{j.name}eff", g2, "couple en sortie du réducteur", "N·m", Cs)
                res.add(f"m{j.name}P", g2, "puissance en sortie", "W", Cs * rate)
                res.add(f"m{j.name}wm", g3, "vitesse du moteur", "tr/min", wm * 30 / np.pi)
                res.add(f"m{j.name}Cm", g3, "couple moteur", "N·m", Cm)
                res.add(f"m{j.name}Pm", g3, "puissance moteur", "W", Cm * wm)
                res.add(f"m{j.name}Pl", g3, "pertes du réducteur", "W", Cm * wm - Cs * rate - Jm * am * wm)
            else:
                res.add(f"m{j.name}eff", g2, "couple moteur" if rot else "effort moteur", "N·m" if rot else "N", eff)
                res.add(f"m{j.name}P", g2, "puissance", "W", eff * rate)
        if j.name in fri:
            q = fri[j.name]
            g4 = f"Liaisons / {j.name} / frottement"
            if j.fric("rot"):
                res.add(f"f{j.name}C", g4, "couple de frottement", "N·m", q[:, 0])
            if j.fric("tr"):
                res.add(f"f{j.name}F", g4, "effort de frottement", "N", q[:, 2])
            res.add(f"f{j.name}P", g4, "puissance dissipée", "W", -(q[:, 0] * q[:, 1] + q[:, 2] * q[:, 3]))
    for c in mech.couplings:
        unit = "N·m" if c.dof_out == "rotation" else "N"
        res.add(f"c{c.name}", f"Couplages / {c.name}", "effort transmis (côté sortie)", unit, cpl[c.name])
    for e in mech.springs:
        g = f"Ressorts / {e.name}"
        res.add(f"s{e.name}L", g, "longueur", "mm", spr[e.name][:, 0] * mm)
        res.add(f"s{e.name}T", g, "tension", "N", spr[e.name][:, 1])
    g = "Énergies"
    res.add("Ec", g, "énergie cinétique", "J", En[:, 0])
    res.add("Ep", g, "énergie potentielle de pesanteur", "J", En[:, 1])
    res.add("Er", g, "énergie des ressorts", "J", En[:, 2])
    res.add("Em", g, "énergie mécanique totale", "J", En.sum(axis=1))
    if fri:
        Pd = sum(-(q[:, 0] * q[:, 1] + q[:, 2] * q[:, 3]) for q in fri.values())
        Ed = np.concatenate([[0.0], np.cumsum(0.5 * (Pd[1:] + Pd[:-1]) * np.diff(res.t))]) if nt > 1 else np.zeros(nt)
        res.add("Ed", g, "énergie dissipée par frottement (cumul)", "J", Ed)
    res.resid = resid
    if not dynamic and np.nanmax(np.abs(resid), initial=0) > 1e-6 * (1 + np.nanmax(np.abs(En), initial=0)):
        res.warnings.append("Équilibre non satisfait exactement : une mobilité n'est pas pilotée (les efforts "
                            "calculés sont ceux de la solution la plus proche ; utiliser la dynamique directe).")
    a = s.analyse(drivers=True)
    if a["h"] > 0:
        res.warnings.append(f"Mécanisme hyperstatique (h = {a['h']}) : certaines composantes des efforts de "
                            "liaison sont indéterminées ; la solution affichée est celle de norme minimale.")
    return res
