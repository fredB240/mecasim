"""Solveur multicorps en coordonnées absolues.

Chaque pièce mobile k possède 6 paramètres de variation (dr, dtheta) exprimés dans
le repère global : r <- r + dr ; R <- exp(dtheta^) R.
Les liaisons fournissent des équations de contrainte Phi(q, t) = 0 et leur
jacobienne J = dPhi/d(dr, dtheta).

- Géométrie : Newton-Raphson (moindres carrés -> gère l'hyperstatisme)
- Mobilité / hyperstatisme : rang de J
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .model import JOINT_TYPES, Mechanism, n_ddl


_I3 = np.eye(3)


def cross(a, b):
    """Produit vectoriel rapide pour deux vecteurs de dimension 3 (np.cross est lent)."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def rotvec_to_matrix(w):
    th = np.linalg.norm(w)
    if th < 1e-14:
        return np.eye(3) + skew(w)
    k = skew(w / th)
    return np.eye(3) + np.sin(th) * k + (1 - np.cos(th)) * k @ k


def orthonormalize(R):
    u, _, vt = np.linalg.svd(R)
    return u @ vt


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


@dataclass
class Row:
    joint: int | None
    label: str          # description de l'équation
    driver: bool = False
    coupling: int | None = None


@dataclass
class Trajectory:
    t: np.ndarray
    R: np.ndarray            # (nt, nb, 3, 3)
    r: np.ndarray            # (nt, nb, 3)
    motor_values: dict = field(default_factory=dict)   # nom liaison -> valeurs
    ok: bool = True
    message: str = ""
    v: np.ndarray = None     # (nt, n) vitesses généralisées (dynamique directe)
    kind: str = "cinematique"


class Solver:
    def __init__(self, mech: Mechanism):
        self.mech = mech
        self.free = [k for k, b in enumerate(mech.bodies) if not b.fixed]
        self.col = {k: 6 * n for n, k in enumerate(self.free)}
        self.n = 6 * len(self.free)
        # angle relatif déroulé (hélicoïdale, moteurs de rotation)
        self.theta = {k: 0.0 for k in range(len(mech.joints))}
        for k, j in enumerate(mech.joints):
            self.theta[k] = self._raw_angle(j)
        self.extra = []          # consignes temporaires : (liaison, "rotation"|"translation", valeur SI)
        self.init_refs()

    def init_refs(self):
        """Références prises dans la position actuelle : constantes des couplages et position de départ
        des moteurs en « loi relative »."""
        mech = self.mech
        self.c0 = {}
        for c, cp in enumerate(mech.couplings):
            qi = self.joint_q(cp.j_in, cp.dof_in)[0]
            qo = self.joint_q(cp.j_out, cp.dof_out)[0]
            self.c0[c] = qo - cp.k_si() * qi
        self.q0 = {}
        for k, j in enumerate(mech.joints):
            m = j.motor
            if m is not None and not m.is_effort and getattr(m, "relative", False):
                self.q0[k] = self.joint_q(k, m.dof)[0] - m.value(0.0)

    def joint_q(self, k, dof):
        """Coordonnée relative d'une liaison (rotation en rad ou translation en m) et sa ligne de jacobienne."""
        j = self.mech.joints[k]
        Pi, Pj, si, sj, Ai, Aj = self._frames(j)
        z = Ai[:, 2]
        if dof == "rotation":
            return self._angle(k, j), self._angle_row(j, z)
        d = Pj - Pi
        return float(z @ d), self._d2_row(j, z, d, si, sj)

    # ------------------------------------------------------------ outils
    def _frames(self, j):
        bi, bj = self.mech.bodies[j.bi], self.mech.bodies[j.bj]
        si_w, sj_w = bi.R @ j.si, bj.R @ j.sj
        Pi, Pj = bi.r + si_w, bj.r + sj_w
        Ai, Aj = bi.R @ j.Ai, bj.R @ j.Aj
        return Pi, Pj, si_w, sj_w, Ai, Aj

    def _raw_angle(self, j):
        _, _, _, _, Ai, Aj = self._frames(j)
        return float(np.arctan2(Aj[:, 0] @ Ai[:, 1], Aj[:, 0] @ Ai[:, 0]))

    def _angle(self, k, j):
        raw = self._raw_angle(j)
        prev = self.theta[k]
        return prev + wrap(raw - prev)

    def _put(self, J, row, body, block_r, block_t):
        if body in self.col:
            c = self.col[body]
            if block_r is not None:
                J[row, c:c + 3] += block_r
            J[row, c + 3:c + 6] += block_t

    # ------------------------------------------------------------ équations
    def constraints(self, t=0.0, drivers=True):
        """Renvoie Phi, J, lignes (description), nu (second membre vitesse)."""
        rows_phi, rows_J, info, nu = [], [], [], []
        n = self.n
        for k, j in enumerate(self.mech.joints):
            Pi, Pj, si, sj, Ai, Aj = self._frames(j)
            d = Pj - Pi
            for eq in JOINT_TYPES[j.jtype]["eqs"]:
                if eq[0] == "sph":
                    Jb = np.zeros((3, n))
                    Si, Sj = skew(si), skew(sj)
                    for a in range(3):
                        self._put(Jb, a, j.bi, -_I3[a], Si[a])
                        self._put(Jb, a, j.bj, _I3[a], -Sj[a])
                    rows_phi.extend(d)
                    rows_J.append(Jb)
                    info += [Row(k, f"{j.name} : coïncidence {c}") for c in "xyz"]
                    nu += [0.0] * 3
                elif eq[0] == "d1":
                    a, b = Ai[:, eq[1]], Aj[:, eq[2]]
                    Jb = np.zeros((1, n))
                    c = cross(a, b)
                    self._put(Jb, 0, j.bi, None, c)
                    self._put(Jb, 0, j.bj, None, -c)
                    rows_phi.append(a @ b)
                    rows_J.append(Jb)
                    info.append(Row(k, f"{j.name} : {'xyz'[eq[1]]}i ⟂ {'xyz'[eq[2]]}j"))
                    nu.append(0.0)
                elif eq[0] == "d2":
                    a = Ai[:, eq[1]]
                    rows_phi.append(a @ d)
                    rows_J.append(self._d2_row(j, a, d, si, sj))
                    info.append(Row(k, f"{j.name} : distance selon {'xyz'[eq[1]]}i"))
                    nu.append(0.0)
                elif eq[0] == "hel":
                    z = Ai[:, 2]
                    p = j.pitch / (2 * np.pi)
                    th = self._angle(k, j)
                    Jb = self._d2_row(j, z, d, si, sj) - p * self._angle_row(j, z)
                    rows_phi.append(z @ d - p * th)
                    rows_J.append(Jb)
                    info.append(Row(k, f"{j.name} : loi hélicoïdale"))
                    nu.append(0.0)
            if drivers and j.motor is not None and not j.motor.is_effort:
                z = Ai[:, 2]
                val = j.motor.value(t) + self.q0.get(k, 0.0)
                v, _ = j.motor.derivatives(t)
                if j.motor.dof == "rotation":
                    rows_phi.append(self._angle(k, j) - val)
                    rows_J.append(self._angle_row(j, z))
                else:
                    rows_phi.append(z @ d - val)
                    rows_J.append(self._d2_row(j, z, d, si, sj))
                info.append(Row(k, f"{j.name} : moteur ({j.motor.dof})", driver=True))
                nu.append(v)
        for k, dof, val in self.extra:
            q, Jq = self.joint_q(k, dof)
            rows_phi.append(q - val)
            rows_J.append(Jq)
            info.append(Row(None, f"{self.mech.joints[k].name} : positionnement"))
            nu.append(0.0)
        for c, cp in enumerate(self.mech.couplings):
            qi, Ji = self.joint_q(cp.j_in, cp.dof_in)
            qo, Jo = self.joint_q(cp.j_out, cp.dof_out)
            k = cp.k_si()
            rows_phi.append(qo - k * qi - self.c0.get(c, 0.0))
            rows_J.append(Jo - k * Ji)
            info.append(Row(None, f"{cp.name} : couplage", coupling=c))
            nu.append(0.0)
        Phi = np.array(rows_phi, float)
        J = np.vstack(rows_J) if rows_J else np.zeros((0, n))
        return Phi, J, info, np.array(nu, float)

    def _d2_row(self, j, a, d, si, sj):
        Jb = np.zeros((1, self.n))
        self._put(Jb, 0, j.bi, -a, cross(a, d + si))
        self._put(Jb, 0, j.bj, a, cross(sj, a))
        return Jb

    def _angle_row(self, j, z):
        Jb = np.zeros((1, self.n))
        self._put(Jb, 0, j.bi, None, -z)
        self._put(Jb, 0, j.bj, None, z)
        return Jb

    # ------------------------------------------------------------ état
    def get_state(self):
        return [(self.mech.bodies[k].R.copy(), self.mech.bodies[k].r.copy()) for k in self.free]

    def set_state(self, st):
        for k, (R, r) in zip(self.free, st):
            self.mech.bodies[k].R, self.mech.bodies[k].r = R.copy(), r.copy()

    def apply(self, dq):
        for k in self.free:
            c = self.col[k]
            b = self.mech.bodies[k]
            b.r = b.r + dq[c:c + 3]
            b.R = rotvec_to_matrix(dq[c + 3:c + 6]) @ b.R

    def _commit_angles(self):
        for k, j in enumerate(self.mech.joints):
            self.theta[k] = self._angle(k, j)

    # ------------------------------------------------------------ géométrie
    def solve_positions(self, t=0.0, drivers=True, tol=1e-10, maxit=80):
        """Newton-Raphson. Renvoie (convergé, erreur max)."""
        if self.n == 0:
            return True, 0.0
        L = max(self.mech.size(), 1e-6)
        err = np.inf
        for it in range(maxit):
            Phi, J, _, _ = self.constraints(t, drivers)
            if len(Phi) == 0:
                return True, 0.0
            err = float(np.max(np.abs(Phi)))
            if err < tol * max(1.0, L):
                self._commit_angles()
                for k in self.free:
                    self.mech.bodies[k].R = orthonormalize(self.mech.bodies[k].R)
                return True, err
            dq = np.linalg.lstsq(J, -Phi, rcond=1e-10)[0]
            # limitation du pas (robustesse loin de la solution)
            s = 1.0
            for k in self.free:
                c = self.col[k]
                s = min(s, 0.5 / max(np.linalg.norm(dq[c + 3:c + 6]), 1e-12),
                        0.3 * L / max(np.linalg.norm(dq[c:c + 3]), 1e-12))
            self.apply(dq * min(s, 1.0))
        return False, err

    def position_joint(self, k, dof, target, step=None, progress=None):
        """Amène la liaison k à la valeur target (rad ou m, mesurée depuis sa position de définition),
        les autres liaisons restant satisfaites ; les moteurs sont ignorés. Progression par petits pas.
        Renvoie (atteint, valeur atteinte)."""
        q = self.joint_q(k, dof)[0]
        if step is None:
            step = np.radians(5) if dof == "rotation" else 0.02 * self.mech.size()
        n = max(1, int(np.ceil(abs(target - q) / step)))
        reached = q
        ok = True
        for i in range(1, n + 1):
            val = q + (target - q) * i / n
            st = self.get_state()
            self.extra = [(k, dof, val)]
            conv, err = self.solve_positions(0.0, drivers=False, maxit=100)
            self.extra = []
            if not conv:
                self.set_state(st)
                self._commit_angles()
                ok = False
                break
            reached = val
            if progress:
                progress(i, n)
        self.extra = []
        return ok, reached

    def analyse(self, drivers=False):
        """Mobilité et hyperstatisme à partir du rang de la jacobienne."""
        Phi, J, info, _ = self.constraints(0.0, drivers)
        nc = J.shape[0]
        if nc and self.n:
            sv = np.linalg.svd(J, compute_uv=False)
            rank = int(np.sum(sv > 1e-8 * max(sv[0], 1.0)))
        else:
            rank = 0
        nb = len(self.mech.bodies)
        nj = len(self.mech.joints)
        # nombre cyclomatique du graphe des liaisons
        parent = list(range(nb))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a
        comps = nb
        for j in self.mech.joints:
            a, b = find(j.bi), find(j.bj)
            if a != b:
                parent[a] = b
                comps -= 1
        # le bâti (toutes les pièces fixes) compte comme une seule classe d'équivalence
        fixed = [k for k, b in enumerate(self.mech.bodies) if b.fixed]
        for a in fixed[1:]:
            ra, rb = find(a), find(fixed[0])
            if ra != rb:
                parent[ra] = rb
                comps -= 1
        p_eff = nb - max(len(fixed) - 1, 0)
        gamma = nj - p_eff + comps
        Ic = sum(n_ddl(j.jtype) for j in self.mech.joints)
        return dict(n=self.n, Ns=nc, rank=rank, m=self.n - rank, h=nc - rank, Ic=Ic, gamma=gamma,
                    Ec=6 * gamma, nb_mobiles=len(self.free), residu=float(np.max(np.abs(Phi))) if nc else 0.0)

    # ------------------------------------------------------------ animation
    def simulate(self, T, nsteps, progress=None):
        mech = self.mech
        nb = len(mech.bodies)
        times = np.linspace(0.0, T, nsteps + 1)
        Rs = np.zeros((len(times), nb, 3, 3))
        rs = np.zeros((len(times), nb, 3))
        motors = {j.name: np.full(len(times), np.nan) for j in mech.joints if j.motor and not j.motor.is_effort}
        hist = []
        ok, msg = True, ""
        last = len(times)
        for i, t in enumerate(times):
            if len(hist) >= 2:        # prédicteur : extrapolation linéaire
                self.set_state([(orthonormalize(R1 @ R0.T @ R1), 2 * r1 - r0)
                                for (R1, r1), (R0, r0) in zip(hist[-1], hist[-2])])
            conv, err = self.solve_positions(t)
            if not conv and hist:
                self.set_state(hist[-1])
                conv, err = self.solve_positions(t, maxit=200)
            if not conv:
                if hist:
                    self.set_state(hist[-1])
                ok = False
                msg = (f"Pas de solution à t = {t:.4f} s (écart {err:.2e}) : position inaccessible, "
                       f"singularité ou blocage du mécanisme.")
                last = i
                break
            hist = (hist + [self.get_state()])[-2:]
            for k, b in enumerate(mech.bodies):
                Rs[i, k], rs[i, k] = b.R, b.r
            for k, j in enumerate(mech.joints):
                if j.name in motors:
                    motors[j.name][i] = j.motor.value(t) + self.q0.get(k, 0.0)
            if progress and progress(i, len(times)) is False:
                ok, msg, last = False, "Calcul interrompu.", i + 1
                break
        tr = Trajectory(times[:last], Rs[:last], rs[:last],
                        {k: v[:last] for k, v in motors.items()}, ok, msg)
        return tr
