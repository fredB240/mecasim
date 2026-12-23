"""Cinématique (vitesses, accélérations), statique et dynamique.

Paramètres de vitesse d'une pièce mobile : (v_G, omega) dans le repère global,
G étant le centre de gravité (origine du repère pièce).

Équations de Newton-Euler au centre de gravité :
    M a + J^T lambda = Q
    J a = gamma
Q : pesanteur, efforts extérieurs, ressorts, moteurs en effort, terme gyroscopique -w x (I w).
L'action de liaison sur les pièces vaut -J^T lambda.
"""
from __future__ import annotations

import math

import numpy as np

from .solver import Solver, Trajectory, orthonormalize, cross


def lstsq(A, b):
    return np.linalg.lstsq(A, b, rcond=1e-10)[0]


class Dynamics:
    EPS_ROT = 1e-3     # rad/s : régularisation du frottement sec (tanh(ω/ε))
    EPS_TR = 1e-4      # m/s

    def __init__(self, solver: Solver):
        self.s = solver
        self.mech = solver.mech
        self.N = {}            # charge radiale de chaque liaison (frottement proportionnel μ·N)
        self.fric_out = {}     # dernier frottement calculé : k -> (C_rot, ω, F_tr, v)

    # ---------------------------------------------------------------- liaisons : vitesses relatives
    def rel_rates(self, j, v):
        """Vitesse de rotation relative autour de z et vitesse de translation relative selon z."""
        Pi, Pj, si, sj, Ai, Aj = self.s._frames(j)
        z = Ai[:, 2]
        d = Pj - Pi
        wi, wj = self.body_vel(v, j.bi)[1], self.body_vel(v, j.bj)[1]
        vrel = self.point_vel(v, j.bj, Pj) - self.point_vel(v, j.bi, Pi)
        return float((wj - wi) @ z), float(cross(wi, z) @ d + z @ vrel), z, Pj

    def _joint_torque(self, Q, j, Pj, z, tau):
        self._add_force(Q, j.bj, Pj, np.zeros(3), tau * z)
        self._add_force(Q, j.bi, Pj, np.zeros(3), -tau * z)

    def _joint_force(self, Q, j, Pj, z, F):
        self._add_force(Q, j.bj, Pj, F * z)
        self._add_force(Q, j.bi, Pj, -F * z)

    def friction(self, Q, v):
        """Frottement dans les liaisons : sec (C0, F0), proportionnel à la charge (μ·N), visqueux (f)."""
        self.fric_out = {}
        if v is None:
            return
        for k, j in enumerate(self.mech.joints):
            pr, pt = j.fric("rot"), j.fric("tr")
            if not pr and not pt:
                continue
            w, vt, z, Pj = self.rel_rates(j, v)
            N = self.N.get(k, 0.0)
            C = F = 0.0
            if pr:
                C = -(pr.get("C0", 0.0) + pr.get("mu", 0.0) * pr.get("r", 0.0) * N) * np.tanh(w / self.EPS_ROT) \
                    - pr.get("f", 0.0) * w
                self._joint_torque(Q, j, Pj, z, C)
            if pt:
                F = -(pt.get("F0", 0.0) + pt.get("mu", 0.0) * N) * np.tanh(vt / self.EPS_TR) - pt.get("f", 0.0) * vt
                self._joint_force(Q, j, Pj, z, F)
            self.fric_out[k] = (C, w, F, vt)

    def has_mu(self):
        return any((j.fric("rot") or {}).get("mu", 0) or (j.fric("tr") or {}).get("mu", 0) for j in self.mech.joints)

    def update_normal(self, lam, J, info):
        """Charge radiale (perpendiculaire à l'axe) de chaque liaison, d'après les multiplicateurs."""
        from .results import joint_torsor
        rows = {}
        for r, row in enumerate(info):
            if row.joint is not None and not row.driver:
                rows.setdefault(row.joint, []).append(r)
        for k, j in enumerate(self.mech.joints):
            if j.friction:
                T = joint_torsor(self, j, rows.get(k, []), lam, J)
                self.N[k] = float(np.hypot(T[0], T[1]))

    def reducer_torque(self, j, Cm, w_out):
        """Couple en sortie du motoréducteur pour un couple moteur Cm (pilotage en effort)."""
        r = j.motor.red
        if not r:
            return Cm
        N, eta = float(r.get("N", 1.0)), float(r.get("eta", 1.0)) or 1.0
        return Cm * N * (eta if Cm * w_out >= 0 else 1.0 / eta)

    # ---------------------------------------------------------------- outils
    def body_vel(self, v, k):
        if k in self.s.col:
            c = self.s.col[k]
            return v[c:c + 3], v[c + 3:c + 6]
        return np.zeros(3), np.zeros(3)

    def point_vel(self, v, k, P):
        vG, w = self.body_vel(v, k)
        return vG + cross(w, P - self.mech.bodies[k].r)

    def mass_matrix(self, t=None, v=None, rotors=False):
        n = self.s.n
        M = np.zeros((n, n))
        for k, c in self.s.col.items():
            b = self.mech.bodies[k]
            M[c:c + 3, c:c + 3] = b.mass * np.eye(3)
            M[c + 3:c + 6, c + 3:c + 6] = b.R @ b.inertia @ b.R.T
        if rotors:      # inertie du rotor ramenée sur l'axe de sortie : η·Jm·N² (moteurs pilotés en effort)
            for k, j in enumerate(self.mech.joints):
                m = j.motor
                if m and m.is_effort and m.red and m.red.get("Jm", 0.0) > 0:
                    r = m.red
                    N, eta = float(r.get("N", 1.0)), float(r.get("eta", 1.0)) or 1.0
                    w = self.rel_rates(j, v)[0] if v is not None else 0.0
                    Cm = m.value(t) if t is not None else 1.0
                    Jr = r["Jm"] * N * N * (eta if Cm * w >= 0 else 1.0 / eta)
                    z = self.s._frames(j)[4][:, 2]
                    a = self.s._angle_row(j, z)[0]
                    M += Jr * np.outer(a, a)
        return M

    def _add_force(self, Q, k, P, F, Mom=None):
        if k not in self.s.col:
            return
        c = self.s.col[k]
        Q[c:c + 3] += F
        Q[c + 3:c + 6] += cross(P - self.mech.bodies[k].r, F)
        if Mom is not None:
            Q[c + 3:c + 6] += Mom

    def spring_state(self, e, v=None):
        B = self.mech.bodies
        pA, pB = B[e.bi].to_world(e.si), B[e.bj].to_world(e.sj)
        d = pB - pA
        L = float(np.linalg.norm(d))
        u = d / L if L > 1e-12 else np.zeros(3)
        Ld = 0.0
        if v is not None:
            Ld = float(u @ (self.point_vel(v, e.bj, pB) - self.point_vel(v, e.bi, pA)))
        T = e.k * (L - e.L0) + e.c * Ld
        return pA, pB, u, L, Ld, T

    def forces(self, t, v=None, gyro=True):
        """Efforts généralisés Q. gyro=False : sans effets d'inertie (quasi-statique) ; les efforts
        dépendant de la vitesse (amortisseurs, frottements) sont pris en compte dès que v est fourni."""
        mech = self.mech
        Q = np.zeros(self.s.n)
        if mech.gravity_on:
            for k in self.s.col:
                b = mech.bodies[k]
                self._add_force(Q, k, b.r, b.mass * mech.gravity)
        for f in mech.forces:
            b = mech.bodies[f.body]
            fac = f.factor(t)
            F = fac * (b.R @ f.F if f.local else f.F)
            Mo = fac * (b.R @ f.M if f.local else f.M)
            self._add_force(Q, f.body, b.to_world(f.s), F, Mo)
        for e in mech.springs:
            pA, pB, u, L, Ld, T = self.spring_state(e, v)
            self._add_force(Q, e.bj, pB, -T * u)
            self._add_force(Q, e.bi, pA, T * u)
        for j in mech.joints:
            if j.motor is None or not j.motor.is_effort:
                continue
            Pi, Pj, si, sj, Ai, Aj = self.s._frames(j)
            z = Ai[:, 2]
            val = j.motor.value(t)
            if j.motor.dof == "rotation":
                w = self.rel_rates(j, v)[0] if v is not None else 1.0
                self._joint_torque(Q, j, Pj, z, self.reducer_torque(j, val, w))
            else:
                self._joint_force(Q, j, Pj, z, val)
        self.friction(Q, v)
        if gyro and v is not None:
            for k, c in self.s.col.items():
                b = mech.bodies[k]
                w = v[c + 3:c + 6]
                Q[c + 3:c + 6] -= cross(w, b.R @ b.inertia @ b.R.T @ w)
        return Q

    # ---------------------------------------------------------------- cinématique
    def velocities(self, t):
        _, J, _, nu = self.s.constraints(t)
        return lstsq(J, nu) if J.shape[0] else np.zeros(self.s.n)

    def jdot_v(self, t, v):
        """(dJ/dt) v par différences finies centrées le long du mouvement."""
        vmax = float(np.max(np.abs(v))) if len(v) else 0.0
        if vmax < 1e-14:
            return np.zeros(self.s.constraints(t)[1].shape[0])
        h = 1e-6 / vmax
        st = self.s.get_state()
        self.s.apply(h * v)
        Jp = self.s.constraints(t)[1]
        self.s.set_state(st)
        self.s.apply(-h * v)
        Jm = self.s.constraints(t)[1]
        self.s.set_state(st)
        return (Jp - Jm) @ v / (2 * h)

    def gamma(self, t, v, info=None):
        if info is None:
            info = self.s.constraints(t)[2]
        g = -self.jdot_v(t, v)
        for r, row in enumerate(info):
            if row.driver:
                g[r] += self.mech.joints[row.joint].motor.derivatives(t)[1]
        return g

    def accelerations(self, t, v):
        _, J, info, _ = self.s.constraints(t)
        if not J.shape[0]:
            return np.zeros(self.s.n)
        return lstsq(J, self.gamma(t, v, info))

    # ---------------------------------------------------------------- efforts
    def inverse(self, t, v, a, inertia=True):
        """Multiplicateurs (efforts de liaison et moteurs) : J^T lambda = Q - M a."""
        _, J, info, _ = self.s.constraints(t)
        Ma = self.mass_matrix() @ a if inertia else 0.0
        lam = np.zeros(J.shape[0])
        for it in range(4 if self.has_mu() else 1):     # frottement μ·N : charge recalculée
            rhs = self.forces(t, v, gyro=inertia) - Ma
            lam = lstsq(J.T, rhs) if J.shape[0] else np.zeros(0)
            if self.has_mu():
                self.update_normal(lam, J, info)
        res = float(np.linalg.norm(J.T @ lam - rhs)) if J.shape[0] else float(np.linalg.norm(rhs))
        return lam, info, J, res

    def forward_acc(self, t, v):
        """Dynamique directe : [M J^T; J 0] [a; lambda] = [Q; gamma]."""
        _, J, info, _ = self.s.constraints(t)
        M = self.mass_matrix(t, v, rotors=True)
        Q = self.forces(t, v)
        n, m = self.s.n, J.shape[0]
        if m == 0:
            return np.linalg.solve(M, Q), np.zeros(0), info, J
        A = np.zeros((n + m, n + m))
        A[:n, :n], A[:n, n:], A[n:, :n] = M, J.T, J
        sol = lstsq(A, np.concatenate([Q, self.gamma(t, v, info)]))
        return sol[:n], sol[n:], info, J

    # ---------------------------------------------------------------- énergie
    def energies(self, v):
        mech = self.mech
        Ec = 0.0
        for k, c in self.s.col.items():
            b = mech.bodies[k]
            vG, w = v[c:c + 3], v[c + 3:c + 6]
            Ec += 0.5 * b.mass * vG @ vG + 0.5 * w @ (b.R @ b.inertia @ b.R.T @ w)
        Ep = 0.0
        if mech.gravity_on:
            Ep = -sum(mech.bodies[k].mass * mech.gravity @ mech.bodies[k].r for k in self.s.col)
        Er = sum(0.5 * e.k * (self.spring_state(e)[3] - e.L0) ** 2 for e in mech.springs)
        return Ec, Ep, Er

    # ---------------------------------------------------------------- dynamique directe
    def simulate_forward(self, T, nsteps, dt_max=1e-3, progress=None):
        s, mech = self.s, self.mech
        nb = len(mech.bodies)
        times = np.linspace(0.0, T, nsteps + 1)
        Rs = np.zeros((len(times), nb, 3, 3))
        rs = np.zeros((len(times), nb, 3))
        vs = np.zeros((len(times), s.n))
        motors = {j.name: np.full(len(times), np.nan) for j in mech.joints if j.motor and not j.motor.is_effort}
        ok, msg = s.solve_positions(0.0, maxit=200)
        if not ok:
            return Trajectory(times[:0], Rs[:0], rs[:0], {}, False,
                              "Position initiale non assemblable.", vs[:0], "dynamique")
        v = self.velocities(0.0)
        dt_out = T / nsteps
        nsub = max(1, math.ceil(dt_out / dt_max - 1e-9))
        h = dt_out / nsub
        msg = ""
        last = len(times)

        def record(i, t):
            for k, b in enumerate(mech.bodies):
                Rs[i, k], rs[i, k] = b.R, b.r
            vs[i] = v
            for j in mech.joints:
                if j.name in motors:
                    motors[j.name][i] = j.motor.value(t)

        record(0, 0.0)
        t = 0.0
        for i in range(1, len(times)):
            for _ in range(nsub):
                base = s.get_state()
                k1v, k1a = v, self.forward_acc(t, v)[0]
                s.apply(0.5 * h * k1v)
                k2v = v + 0.5 * h * k1a
                k2a = self.forward_acc(t + 0.5 * h, k2v)[0]
                s.set_state(base)
                s.apply(0.5 * h * k2v)
                k3v = v + 0.5 * h * k2a
                k3a = self.forward_acc(t + 0.5 * h, k3v)[0]
                s.set_state(base)
                s.apply(h * k3v)
                k4v = v + h * k3a
                k4a = self.forward_acc(t + h, k4v)[0]
                s.set_state(base)
                s.apply(h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v))
                v = v + h / 6 * (k1a + 2 * k2a + 2 * k3a + k4a)
                t += h
                # projection sur les contraintes (positions puis vitesses)
                conv, err = s.solve_positions(t, maxit=50)
                if not conv or not np.all(np.isfinite(v)):
                    ok = False
                    msg = f"Divergence à t = {t:.4f} s (écart {err:.1e}) : réduire le pas ou vérifier le modèle."
                    break
                _, J, info, nu = s.constraints(t)
                if J.shape[0]:
                    v = v - lstsq(J, J @ v - nu)
                if self.has_mu():
                    _, lam, info, J = self.forward_acc(t, v)
                    self.update_normal(lam, J, info)
            if not ok:
                last = i
                break
            record(i, times[i])
            if progress and progress(i, len(times)) is False:
                ok, msg, last = False, "Calcul interrompu.", i + 1
                break
        return Trajectory(times[:last], Rs[:last], rs[:last], {k: x[:last] for k, x in motors.items()},
                          ok, msg, vs[:last], "dynamique")
