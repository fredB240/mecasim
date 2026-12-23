"""Modèle du mécanisme : pièces, liaisons, moteurs, sauvegarde du projet."""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field

import numpy as np

# ---------------------------------------------------------------------------
# Catalogue des liaisons normalisées (NF EN ISO 3952)
#   eqs : primitives de contrainte écrites entre le repère i (pièce i) et j (pièce j)
#     ("sph",)        Pj - Pi = 0                     (3 équations)
#     ("d1", a, b)    a_i . b_j = 0                    (perpendicularité)
#     ("d2", a)       a_i . (Pj - Pi) = 0               (point dans un plan)
#     ("hel",)        z_i.(Pj-Pi) - pas/2pi * theta = 0 (hélicoïdale)
#   ddl : mobilités autorisées, exprimées dans le repère de la liaison
#   role: entité géométrique qui définit le repère
# ---------------------------------------------------------------------------
JOINT_TYPES = {
    "pivot": dict(label="Pivot", ddl="Rz", role="axe", motors=["rotation"],
                  eqs=[("sph",), ("d1", 2, 0), ("d1", 2, 1)]),
    "glissiere": dict(label="Glissière", ddl="Tz", role="axe", motors=["translation"],
                      eqs=[("d2", 0), ("d2", 1), ("d1", 2, 0), ("d1", 2, 1), ("d1", 0, 1)]),
    "pivot_glissant": dict(label="Pivot glissant", ddl="Tz Rz", role="axe", motors=["rotation", "translation"],
                           eqs=[("d2", 0), ("d2", 1), ("d1", 2, 0), ("d1", 2, 1)]),
    "helicoidale": dict(label="Hélicoïdale", ddl="Tz Rz (liés)", role="axe", motors=["rotation"],
                        eqs=[("d2", 0), ("d2", 1), ("d1", 2, 0), ("d1", 2, 1), ("hel",)]),
    "rotule": dict(label="Rotule (sphérique)", ddl="Rx Ry Rz", role="point", motors=[],
                   eqs=[("sph",)]),
    "rotule_doigt": dict(label="Rotule à doigt", ddl="Rx Ry", role="point", motors=[],
                         eqs=[("sph",), ("d1", 0, 1)]),
    "appui_plan": dict(label="Appui plan", ddl="Tx Ty Rz", role="plan", motors=[],
                       eqs=[("d2", 2), ("d1", 2, 0), ("d1", 2, 1)]),
    "lineaire_annulaire": dict(label="Linéaire annulaire (sphère-cylindre)", ddl="Tz Rx Ry Rz", role="axe_point",
                               motors=[], eqs=[("d2", 0), ("d2", 1)]),
    "lineaire_rectiligne": dict(label="Linéaire rectiligne (cylindre-plan)", ddl="Tx Ty Rx Rz", role="plan_ligne",
                                motors=[], eqs=[("d2", 2), ("d1", 2, 0)]),
    "ponctuelle": dict(label="Ponctuelle (sphère-plan)", ddl="Tx Ty Rx Ry Rz", role="plan_point", motors=[],
                       eqs=[("d2", 2)]),
    "encastrement": dict(label="Encastrement", ddl="aucun", role="point", motors=[],
                         eqs=[("sph",), ("d1", 2, 0), ("d1", 2, 1), ("d1", 0, 1)]),
}


FRICTION_ROT = ("pivot", "pivot_glissant", "helicoidale")
FRICTION_TR = ("glissiere", "pivot_glissant")


def n_equations(jtype: str) -> int:
    return sum(3 if e[0] == "sph" else 1 for e in JOINT_TYPES[jtype]["eqs"])


def n_ddl(jtype: str) -> int:
    return 6 - n_equations(jtype)


# ---------------------------------------------------------------------------
@dataclass
class Body:
    name: str
    color: tuple
    vertices: np.ndarray        # repère pièce (origine au CdG), m
    triangles: np.ndarray
    tri_face: np.ndarray
    features: list              # FaceFeature exprimées dans le repère pièce
    volume: float
    inertia_unit: np.ndarray    # au CdG, axes pièce, pour masse volumique 1
    source: tuple = ("", 0)     # (fichier STEP, indice de la pièce)
    density: float = 7800.0
    fixed: bool = False
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    r: np.ndarray = field(default_factory=lambda: np.zeros(3))
    R0: np.ndarray = None
    r0: np.ndarray = None
    visible: bool = True
    edge_points: np.ndarray = None     # repère pièce
    edge_segments: np.ndarray = None
    seg_edge: np.ndarray = None
    edge_features: list = field(default_factory=list)
    Rimp: np.ndarray = None            # position à l'import
    rimp: np.ndarray = None

    @property
    def mass(self):
        return self.density * self.volume

    @property
    def inertia(self):
        return self.density * self.inertia_unit

    def matrix(self, R=None, r=None):
        M = np.eye(4)
        M[:3, :3] = self.R if R is None else R
        M[:3, 3] = self.r if r is None else r
        return M

    def to_world(self, p):
        return self.R @ p + self.r

    def to_local(self, p):
        return self.R.T @ (np.asarray(p) - self.r)

    def feature_world(self, face, edge=None):
        """Entité de la face (ou de l'arête) exprimée dans le repère global."""
        f = self.edge_features[edge] if edge is not None else self.features[face]
        return dict(kind=f.kind, point=self.to_world(f.point),
                    axis=None if f.axis is None else self.R @ f.axis, radius=f.radius)


@dataclass
class Motor:
    dof: str = "rotation"        # rotation (degrés) ou translation (mm)
    law: str = "constante"       # constante | sinus | expression | trapeze | profil
    params: dict = field(default_factory=lambda: {"v": 360.0})
    expr: str = ""
    mode: str = "mouvement"      # mouvement (consigne de position) | effort (couple N·m ou force N)
    # motoréducteur (rotation) : {"N": rapport ω_moteur/ω_sortie, "eta": rendement, "Jm": inertie rotor kg·m²,
    #                             "cote": "moteur" | "sortie" (côté où la loi de mouvement est exprimée)}
    reducer: dict | None = None
    relative: bool = False       # loi comptée depuis la position de départ (sinon depuis la définition)

    @property
    def red(self):
        """Paramètres du motoréducteur, ou None (rotation uniquement)."""
        if self.reducer and self.dof == "rotation" and self.reducer.get("N", 1.0):
            return self.reducer
        return None

    def _red_div(self):
        r = self.red
        if r and not self.is_effort and r.get("cote", "moteur") == "moteur":
            return float(r.get("N", 1.0))
        return 1.0

    def expression(self) -> str:
        p = self.params
        if self.law == "constante":
            return f"{p.get('v', 0.0)}" if self.is_effort else f"{p.get('v', 0.0)}*t"
        if self.law == "sinus":
            return f"{p.get('a', 30.0)}*sin(2*pi*{p.get('f', 1.0)}*t)"
        return self.expr or "0"

    @property
    def is_effort(self):
        return self.mode == "effort"

    def unit(self):
        if self.is_effort:
            return "N·m" if self.dof == "rotation" else "N"
        return "°" if self.dof == "rotation" else "mm"

    def _scale(self):
        if self.is_effort:
            return 1.0
        return np.pi / 180.0 if self.dof == "rotation" else 1e-3

    def value(self, t):
        """Consigne en unités SI (rad, m, N·m ou N)."""
        if self.law in ("trapeze", "profil"):
            from .laws import evaluate
            return self._scale() / self._red_div() * evaluate(self.law, self.params, t, self.is_effort)[0]
        return self._scale() / self._red_div() * float(safe_eval(self.expression(), t))

    def derivatives(self, t, h=1e-4):
        if self.law in ("trapeze", "profil"):
            from .laws import evaluate
            _, v, a = evaluate(self.law, self.params, t, self.is_effort)
            k = self._scale() / self._red_div()
            return k * v, k * a
        f = self.value
        v = (f(t + h) - f(t - h)) / (2 * h)
        a = (f(t + h) - 2 * f(t) + f(t - h)) / (h * h)
        return v, a


_SAFE = {k: getattr(np, k) for k in ("sin", "cos", "tan", "arcsin", "arccos", "arctan", "sqrt",
                                     "exp", "log", "abs", "sign", "pi", "tanh", "minimum", "maximum",
                                     "clip", "where", "floor", "mod")}
_SAFE.update(asin=np.arcsin, acos=np.arccos, atan=np.arctan, min=np.minimum, max=np.maximum)


def safe_eval(expr: str, t: float):
    return eval(expr, {"__builtins__": {}}, dict(_SAFE, t=t))


@dataclass
class Joint:
    name: str
    jtype: str
    bi: int
    bj: int
    si: np.ndarray            # origine du repère de liaison dans la pièce i
    Ai: np.ndarray            # axes (colonnes x, y, z) dans la pièce i
    sj: np.ndarray
    Aj: np.ndarray
    pitch: float = 0.0        # pas de l'hélicoïdale (m / tour), signe = sens du filet
    motor: Motor | None = None
    # frottement : {"rot": {"C0": N·m, "f": N·m·s/rad, "mu": -, "r": m}, "tr": {"F0": N, "f": N·s/m, "mu": -}}
    friction: dict | None = None

    def fric(self, dof):
        """Paramètres de frottement actifs pour « rot » ou « tr », sinon None."""
        if not self.friction:
            return None
        if dof == "rot" and self.jtype not in FRICTION_ROT:
            return None
        if dof == "tr" and self.jtype not in FRICTION_TR:
            return None
        p = self.friction.get(dof)
        if not p or not any(abs(p.get(k, 0.0)) > 0 for k in ("C0", "F0", "f", "mu")):
            return None
        return p

    @property
    def type_label(self):
        return JOINT_TYPES[self.jtype]["label"]


@dataclass
class Coupling:
    """Couplage entre les mouvements de deux liaisons (engrenage, réducteur, pignon-crémaillère, vis-écrou) :
    q_sortie = k · q_entrée + constante, avec q = rotation (rad) ou translation (m) selon l'axe z de la liaison.
    k est saisi en unités d'interface : rot→rot sans unité, rot→trans en mm/tr, trans→rot en tr/mm."""
    name: str
    j_in: int
    dof_in: str          # "rotation" | "translation"
    j_out: int
    dof_out: str
    k: float = 1.0

    def k_si(self):
        a, b = self.dof_in, self.dof_out
        if a == b:
            return self.k
        if a == "rotation":                      # mm/tr -> m/rad
            return self.k * 1e-3 / (2 * np.pi)
        return self.k * 2 * np.pi / 1e-3         # tr/mm -> rad/m


@dataclass
class TrackedPoint:
    """Point d'une pièce dont on calcule trajectoire, vitesse, accélération."""
    name: str
    body: int
    s: np.ndarray                 # coordonnées dans le repère pièce (m)
    show_traj: bool = True


@dataclass
class ExtForce:
    """Effort extérieur appliqué en un point d'une pièce : F(t) = f(t)·F0, M(t) = f(t)·M0."""
    name: str
    body: int
    s: np.ndarray
    F: np.ndarray = field(default_factory=lambda: np.zeros(3))   # N
    M: np.ndarray = field(default_factory=lambda: np.zeros(3))   # N·m
    local: bool = False           # composantes dans le repère de la pièce (suiveur)
    expr: str = "1"               # facteur multiplicatif f(t)

    def factor(self, t):
        return float(safe_eval(self.expr or "1", t))


@dataclass
class Spring:
    """Ressort-amortisseur linéaire entre deux points : T = k (L - L0) + c dL/dt."""
    name: str
    bi: int
    si: np.ndarray
    bj: int
    sj: np.ndarray
    k: float = 1000.0             # N/m
    L0: float = 0.0               # m
    c: float = 0.0                # N·s/m


class Mechanism:
    def __init__(self):
        self.bodies: list[Body] = []
        self.joints: list[Joint] = []
        self.step_files: list[str] = []
        self.points: list[TrackedPoint] = []
        self.forces: list[ExtForce] = []
        self.springs: list[Spring] = []
        self.couplings: list[Coupling] = []
        self.gravity = np.array([0.0, 0.0, -9.81])
        self.gravity_on = True
        self.sim = {"duree": 1.0, "pas": 200, "type": "cinematique", "inertie": True}
        self.project_path: str | None = None

    # ---------------------------------------------------------------- pièces
    def add_step(self, path, parts):
        path = os.path.abspath(path)
        if path not in self.step_files:
            self.step_files.append(path)
        new = []
        for k, p in enumerate(parts):
            com = p.com
            from .cad import FaceFeature
            feats = [FaceFeature(f.kind, f.point - com if f.kind not in ("autre", "courbe") else f.point,
                                 f.axis, f.radius) for f in p.features]
            efeats = [FaceFeature(f.kind, f.point - com if f.kind != "courbe" else f.point, f.axis, f.radius)
                      for f in (p.edge_features or [])]
            ep = p.edge_points - com if p.edge_points is not None and len(p.edge_points) else np.zeros((0, 3))
            b = Body(name=p.name, color=tuple(p.color), vertices=p.vertices - com, triangles=p.triangles,
                     tri_face=p.tri_face, features=feats, volume=p.volume, inertia_unit=p.inertia_unit,
                     source=(path, k), edge_points=ep,
                     edge_segments=p.edge_segments if p.edge_segments is not None else np.zeros((0, 2), int),
                     seg_edge=p.seg_edge if p.seg_edge is not None else np.zeros(0, int), edge_features=efeats)
            b.r = com.copy()
            b.R0, b.r0 = b.R.copy(), b.r.copy()
            b.Rimp, b.rimp = b.R.copy(), b.r.copy()
            new.append(b)
        if not self.bodies and new:
            new[0].fixed = True      # première pièce = bâti par défaut
        self.bodies.extend(new)
        return new

    def remove_joint(self, k):
        self.couplings = [c for c in self.couplings if k not in (c.j_in, c.j_out)]
        for c in self.couplings:
            c.j_in -= c.j_in > k
            c.j_out -= c.j_out > k
        del self.joints[k]

    def remove_body(self, idx):
        for k in reversed(range(len(self.joints))):
            if idx in (self.joints[k].bi, self.joints[k].bj):
                self.remove_joint(k)
        self.springs = [e for e in self.springs if idx not in (e.bi, e.bj)]
        self.points = [e for e in self.points if e.body != idx]
        self.forces = [e for e in self.forces if e.body != idx]

        def sh(i):
            return i - 1 if i > idx else i
        for j in self.joints + self.springs:
            j.bi, j.bj = sh(j.bi), sh(j.bj)
        for e in self.points + self.forces:
            e.body = sh(e.body)
        del self.bodies[idx]

    def unique_name(self, base, items):
        names = {e.name for e in items}
        k = 1
        while f"{base} {k}" in names:
            k += 1
        return f"{base} {k}"

    def reorient(self, P):
        """Change le repère général : nouvelles coordonnées = P · anciennes (P rotation 3×3).
        Les pièces, leurs positions de référence et les efforts exprimés en global sont tournés ;
        la pesanteur reste définie dans le nouveau repère."""
        P = np.asarray(P, float)
        for b in self.bodies:
            b.R, b.r = P @ b.R, P @ b.r
            if b.R0 is not None:
                b.R0, b.r0 = P @ b.R0, P @ b.r0
            if b.Rimp is not None:
                b.Rimp, b.rimp = P @ b.Rimp, P @ b.rimp
        for f in self.forces:
            if not f.local:
                f.F, f.M = P @ f.F, P @ f.M

    def reset_positions(self):
        for b in self.bodies:
            b.R, b.r = b.R0.copy(), b.r0.copy()

    def size(self):
        if not self.bodies:
            return 1.0
        pts = np.vstack([b.vertices @ b.R.T + b.r for b in self.bodies])
        return float(np.linalg.norm(pts.max(0) - pts.min(0))) or 1.0

    def unique_joint_name(self, jtype):
        base = JOINT_TYPES[jtype]["label"].split(" ")[0]
        k = 1
        names = {j.name for j in self.joints}
        while f"{base} {k}" in names:
            k += 1
        return f"{base} {k}"

    # ---------------------------------------------------------------- projet
    def to_dict(self, base_dir):
        def rel(p):
            try:
                return os.path.relpath(p, base_dir)
            except ValueError:
                return p
        files = [rel(p) for p in self.step_files]
        bodies = []
        for b in self.bodies:
            bodies.append(dict(file=self.step_files.index(b.source[0]), index=b.source[1], name=b.name,
                               fixed=b.fixed, density=b.density, color=list(b.color),
                               R=b.R.tolist(), r=b.r.tolist(), R0=b.R0.tolist(), r0=b.r0.tolist()))
        joints = []
        for j in self.joints:
            d = dict(name=j.name, type=j.jtype, bi=j.bi, bj=j.bj, si=j.si.tolist(), Ai=j.Ai.tolist(),
                     sj=j.sj.tolist(), Aj=j.Aj.tolist(), pitch=j.pitch)
            if j.motor:
                d["motor"] = dict(dof=j.motor.dof, law=j.motor.law, params=j.motor.params, expr=j.motor.expr,
                                  mode=j.motor.mode, reducer=j.motor.reducer, relative=j.motor.relative)
            if j.friction:
                d["friction"] = j.friction
            joints.append(d)
        L = lambda a: np.asarray(a).tolist()
        points = [dict(name=p.name, body=p.body, s=L(p.s), show_traj=p.show_traj) for p in self.points]
        forces = [dict(name=f.name, body=f.body, s=L(f.s), F=L(f.F), M=L(f.M), local=f.local, expr=f.expr)
                  for f in self.forces]
        springs = [dict(name=e.name, bi=e.bi, si=L(e.si), bj=e.bj, sj=L(e.sj), k=e.k, L0=e.L0, c=e.c)
                   for e in self.springs]
        couplings = [dict(name=c.name, j_in=c.j_in, dof_in=c.dof_in, j_out=c.j_out, dof_out=c.dof_out, k=c.k)
                     for c in self.couplings]
        return dict(format="mecasim", version=3, couplings=couplings, step_files=files, bodies=bodies, joints=joints,
                    points=points, forces=forces, springs=springs,
                    gravity=self.gravity.tolist(), gravity_on=self.gravity_on, sim=self.sim)

    def save(self, path):
        path = os.path.abspath(path)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(os.path.dirname(path)), f, indent=1, ensure_ascii=False)
        self.project_path = path

    @classmethod
    def load(cls, path, loader):
        """loader(path) -> list[PartData] (cad.load_step)."""
        path = os.path.abspath(path)
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        base = os.path.dirname(path)
        m = cls()
        cache = {}
        files = []
        for fp in d["step_files"]:
            full = fp if os.path.isabs(fp) else os.path.normpath(os.path.join(base, fp))
            files.append(full)
        for bd in d["bodies"]:
            fp = files[bd["file"]]
            if fp not in cache:
                tmp = cls()
                cache[fp] = tmp.add_step(fp, loader(fp))
            b = cache[fp][bd["index"]]
            b.name, b.fixed, b.density, b.color = bd["name"], bd["fixed"], bd["density"], tuple(bd["color"])
            b.R, b.r = np.array(bd["R"]), np.array(bd["r"])
            b.R0, b.r0 = np.array(bd["R0"]), np.array(bd["r0"])
            m.bodies.append(b)
        m.step_files = files
        for jd in d["joints"]:
            mot = None
            if "motor" in jd:
                md = jd["motor"]
                mot = Motor(md["dof"], md["law"], md["params"], md.get("expr", ""), md.get("mode", "mouvement"),
                            md.get("reducer"), md.get("relative", False))
            m.joints.append(Joint(jd["name"], jd["type"], jd["bi"], jd["bj"], np.array(jd["si"]),
                                  np.array(jd["Ai"]), np.array(jd["sj"]), np.array(jd["Aj"]),
                                  jd.get("pitch", 0.0), mot, jd.get("friction")))
        m.couplings = [Coupling(c["name"], c["j_in"], c["dof_in"], c["j_out"], c["dof_out"], c["k"])
                       for c in d.get("couplings", [])]
        A = np.array
        m.points = [TrackedPoint(p["name"], p["body"], A(p["s"]), p.get("show_traj", True))
                    for p in d.get("points", [])]
        m.forces = [ExtForce(f["name"], f["body"], A(f["s"]), A(f["F"]), A(f["M"]), f.get("local", False),
                             f.get("expr", "1")) for f in d.get("forces", [])]
        m.springs = [Spring(e["name"], e["bi"], A(e["si"]), e["bj"], A(e["sj"]), e["k"], e["L0"], e["c"])
                     for e in d.get("springs", [])]
        m.gravity_on = d.get("gravity_on", True)
        m.gravity = np.array(d.get("gravity", [0, 0, -9.81]))
        m.sim.update(d.get("sim", {}))
        m.project_path = path
        return m
