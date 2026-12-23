"""Construction des repères de liaison à partir des faces sélectionnées."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .model import JOINT_TYPES, Joint, Mechanism


@dataclass
class Selection:
    body: int
    face: int
    point: np.ndarray        # point cliqué (global)
    normal: np.ndarray       # normale du triangle cliqué (global)
    edge: int | None = None  # arête sélectionnée (sinon face)

    def describe(self, mech: Mechanism):
        b = mech.bodies[self.body]
        if self.edge is not None:
            f = b.edge_features[self.edge] if self.edge < len(b.edge_features) else None
            what = f"arête {self.edge + 1}"
        else:
            f = b.features[self.face] if self.face < len(b.features) else None
            what = f"face {self.face + 1}"
        kind = f.kind if f else "?"
        extra = f" R={f.radius * 1e3:.2f} mm" if f and f.radius else ""
        return f"{b.name} – {what} ({kind}{extra})"


class JointError(ValueError):
    pass


def _unit(v):
    n = np.linalg.norm(v)
    if n < 1e-12:
        raise JointError("Direction nulle")
    return v / n


def _perp(z, hint=None):
    """Axe x perpendiculaire à z (projection de hint si fourni)."""
    if hint is not None:
        x = hint - (hint @ z) * z
        if np.linalg.norm(x) > 1e-6:
            return _unit(x)
    e = np.eye(3)[int(np.argmin(np.abs(z)))]
    return _unit(np.cross(z, np.cross(e, z)))


def _frame(origin, z, x_hint=None):
    z = _unit(z)
    x = _perp(z, x_hint)
    y = np.cross(z, x)
    return origin, np.column_stack([x, y, z])


# ---------------------------------------------------------------- entités
def feat(mech, sel):
    return mech.bodies[sel.body].feature_world(sel.face, sel.edge)


def get_axis(mech, sel):
    """(point de l'axe le plus proche du clic, direction) ou None."""
    f = feat(mech, sel)
    if f["kind"] == "cercle":                      # axe du cercle, origine au centre
        return f["point"].copy(), _unit(f["axis"])
    if f["kind"] in ("cylindre", "cone", "tore", "droite") and f["axis"] is not None:
        a = _unit(f["axis"])
        p0 = f["point"]
        return p0 + ((sel.point - p0) @ a) * a, a
    return None


def get_plane(mech, sel):
    f = feat(mech, sel)
    if f["kind"] == "plan":
        return sel.point.copy(), _unit(f["axis"])
    if f["kind"] == "cercle":                      # plan du cercle
        return f["point"].copy(), _unit(f["axis"])
    return None


def get_point(mech, sel):
    f = feat(mech, sel)
    if f["kind"] in ("sphere", "cercle"):
        return f["point"].copy()
    ax = get_axis(mech, sel)
    if ax is not None:
        return ax[0]
    return sel.point.copy()


def get_normal(mech, sel):
    pl = get_plane(mech, sel)
    if pl is not None:
        return pl[1]
    if np.linalg.norm(sel.normal) < 1e-9:
        raise JointError("Impossible de déduire une direction de cette entité.")
    return _unit(sel.normal)


# ---------------------------------------------------------------- repère
def joint_frame(mech, jtype, s1, s2):
    """Renvoie (origine, axes, swap) dans le repère global.
    swap=True si la pièce portant l'entité de référence est celle de la sélection 2."""
    role = JOINT_TYPES[jtype]["role"]
    swap = False
    if role == "axe":
        ax = get_axis(mech, s1)
        if ax is None:
            ax = get_axis(mech, s2)
        if ax is None:
            n1, n2 = get_normal(mech, s1), get_normal(mech, s2)
            c = np.cross(n1, n2)
            if np.linalg.norm(c) > 1e-3:            # deux plans sécants -> leur intersection
                ax = (s1.point, _unit(c))
            else:
                ax = (s1.point, n1)
        return (*_frame(*ax), swap)
    if role == "point":
        f1, f2 = feat(mech, s1), feat(mech, s2)
        if f1["kind"] not in ("sphere", "cercle") and f2["kind"] in ("sphere", "cercle"):
            o = get_point(mech, s2)
        else:
            o = get_point(mech, s1)
        ax = get_axis(mech, s1) or get_axis(mech, s2)
        z = ax[1] if ax is not None else get_normal(mech, s1)
        return (*_frame(o, z), swap)
    if role == "plan":
        pl = get_plane(mech, s1) or get_plane(mech, s2) or (s1.point, get_normal(mech, s1))
        return (*_frame(*pl), swap)
    if role == "plan_point":           # plan sur la pièce i, point sur la pièce j
        pl = get_plane(mech, s1)
        other = s2
        if pl is None and get_plane(mech, s2) is not None:
            pl, other, swap = get_plane(mech, s2), s1, True
        if pl is None:
            pl = (s1.point, get_normal(mech, s1))
        return (*_frame(get_point(mech, other), pl[1]), swap)
    if role == "axe_point":            # axe sur la pièce i, point (centre de sphère) sur j
        ax = get_axis(mech, s1)
        other = s2
        if ax is None and get_axis(mech, s2) is not None:
            ax, other, swap = get_axis(mech, s2), s1, True
        if ax is None:
            raise JointError("Linéaire annulaire : sélectionner une face cylindrique (axe).")
        p = get_point(mech, other)
        o = ax[0] + ((p - ax[0]) @ ax[1]) * ax[1]
        return (*_frame(o, ax[1]), swap)
    if role == "plan_ligne":           # plan sur la pièce i, ligne (axe de cylindre) sur j
        pl = get_plane(mech, s1)
        other = s2
        if pl is None and get_plane(mech, s2) is not None:
            pl, other, swap = get_plane(mech, s2), s1, True
        if pl is None:
            raise JointError("Linéaire rectiligne : sélectionner une face plane.")
        ax = get_axis(mech, other)
        hint = ax[1] if ax is not None else None
        o = ax[0] if ax is not None else other.point
        return (*_frame(o, pl[1], hint), swap)
    raise JointError(role)


def _aligned_marker_j(mech, jtype, sel, O, A):
    """Repère de la pièce j construit sur sa propre entité (mode « aligner »)."""
    role = JOINT_TYPES[jtype]["role"]
    z_i, x_i = A[:, 2], A[:, 0]
    if role == "axe":
        ax = get_axis(mech, sel)
        if ax is None:
            return None
        z = ax[1] if ax[1] @ z_i >= 0 else -ax[1]
        o = ax[0] + ((O - ax[0]) @ z) * z          # conserve la position axiale
        return _frame(o, z, x_i)
    if role == "point":
        return _frame(get_point(mech, sel), z_i, x_i)
    if role == "plan":
        pl = get_plane(mech, sel)
        if pl is None:
            return None
        z = -pl[1]                                  # faces en vis-à-vis : normales opposées
        o = O - ((O - pl[0]) @ z) * z               # projection de l'origine sur le plan
        return _frame(o, z, x_i)
    return None


def build_joint(mech: Mechanism, jtype: str, s1: Selection, s2: Selection, name: str,
                flip=False, align=False, pitch=0.0, motor=None) -> Joint:
    if s1.body == s2.body:
        raise JointError("Les deux faces doivent appartenir à deux pièces différentes.")
    O, A, swap = joint_frame(mech, jtype, s1, s2)
    if flip:
        A = np.column_stack([A[:, 0], -A[:, 1], -A[:, 2]])
    si_sel, sj_sel = (s2, s1) if swap else (s1, s2)
    bi, bj = si_sel.body, sj_sel.body
    Bi, Bj = mech.bodies[bi], mech.bodies[bj]
    Oj, Aj = O, A
    if align:
        mj = _aligned_marker_j(mech, jtype, sj_sel, O, A)
        if mj is not None:
            Oj, Aj = mj
    return Joint(name=name, jtype=jtype, bi=bi, bj=bj,
                 si=Bi.to_local(O), Ai=Bi.R.T @ A, sj=Bj.to_local(Oj), Aj=Bj.R.T @ Aj,
                 pitch=pitch, motor=motor)


def joint_world_frame(mech, j: Joint):
    b = mech.bodies[j.bi]
    return b.to_world(j.si), b.R @ j.Ai
