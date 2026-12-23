"""Lois de pilotage analytiques : trapèze de vitesse et profil dessiné.

Chaque loi renvoie (q, q', q'') en unités d'interface (° ou mm, N·m ou N).
- Pilotage en mouvement : le profil (trapèze ou dessin) est celui de la VITESSE ;
  q est la position obtenue par intégration exacte.
- Pilotage en effort : le profil est celui de l'EFFORT lui-même.
"""
from __future__ import annotations

import math

import numpy as np


def trapeze_segment(tau, D, T, ta, td):
    """Déplacement D en T secondes, accélération pendant ta, décélération pendant td."""
    ta = max(ta, 1e-9)
    td = max(td, 1e-9)
    if ta + td > T:
        s = T / (ta + td)
        ta, td = ta * s, td * s
    V = D / (T - 0.5 * (ta + td))
    if tau <= 0:
        return 0.0, 0.0, 0.0
    if tau < ta:
        a = V / ta
        return 0.5 * a * tau ** 2, a * tau, a
    if tau < T - td:
        return 0.5 * V * ta + V * (tau - ta), V, 0.0
    if tau < T:
        a = V / td
        r = T - tau
        return D - 0.5 * a * r ** 2, a * r, -a
    return D, 0.0, 0.0


def trapeze_info(p):
    """Vitesse et accélérations maximales (unités/s, unités/s²) du trapèze de vitesse."""
    D, T, ta, td = p.get("D", 90.0), p.get("T", 1.0), p.get("ta", 0.25), p.get("td", 0.25)
    ta, td = max(ta, 1e-9), max(td, 1e-9)
    if ta + td > T:
        s = T / (ta + td)
        ta, td = ta * s, td * s
    V = D / (T - 0.5 * (ta + td))
    return V, V / ta, V / td


def trapeze(p, t, effort=False):
    D = p.get("D", 90.0)
    t0 = p.get("t0", 0.0)
    T = max(p.get("T", 1.0), 1e-6)
    ta, td = p.get("ta", 0.25), p.get("td", 0.25)
    pause = max(p.get("pause", 0.0), 0.0)
    retour = bool(p.get("retour", False))
    cycle = bool(p.get("cycle", False))
    Tc = (T + pause) * (2 if retour else 1)
    tau = t - t0
    n = 0
    if cycle and tau > 0:
        n = math.floor(tau / Tc)
        tau -= n * Tc
    q, v, a = trapeze_segment(tau, D, T, ta, td)
    if retour:
        q2, v2, a2 = trapeze_segment(tau - T - pause, -D, T, ta, td)
        q, v, a = q + q2, v + v2, a + a2
    if effort:                      # le trapèze décrit l'effort : on renvoie la « vitesse » normalisée
        Vm = trapeze_info(p)[0]
        k = D / Vm if abs(Vm) > 1e-12 else 0.0
        return v * k, a * k, 0.0
    if cycle and not retour:
        q += n * D
    return q, v, a


def _profile_points(p):
    pts = sorted((float(a), float(b)) for a, b in p.get("pts", [(0.0, 0.0), (1.0, 0.0)]))
    if not pts:
        pts = [(0.0, 0.0)]
    if pts[0][0] > 0:
        pts.insert(0, (0.0, pts[0][1]))
    return np.array(pts)


def profile(p, t, effort=False):
    P = _profile_points(p)
    ts, vs = P[:, 0], P[:, 1]
    cycle = bool(p.get("cycle", False)) and ts[-1] > 0
    n = 0
    if cycle and t > ts[-1]:
        n = math.floor(t / ts[-1])
        t -= n * ts[-1]
    if t <= ts[0]:
        v, a, q = vs[0], 0.0, vs[0] * (t - ts[0])
    elif t >= ts[-1]:
        area = np.sum(0.5 * (vs[1:] + vs[:-1]) * np.diff(ts))
        v, a, q = vs[-1], 0.0, area + vs[-1] * (t - ts[-1])
    else:
        i = int(np.searchsorted(ts, t, side="right") - 1)
        dt = ts[i + 1] - ts[i]
        a = (vs[i + 1] - vs[i]) / dt if dt > 0 else 0.0
        tau = t - ts[i]
        area = np.sum(0.5 * (vs[1:i + 1] + vs[:i]) * np.diff(ts[:i + 1]))
        v = vs[i] + a * tau
        q = area + vs[i] * tau + 0.5 * a * tau ** 2
    if effort:
        return float(v), float(a), 0.0
    if cycle:
        q += n * np.sum(0.5 * (vs[1:] + vs[:-1]) * np.diff(ts))
    return float(q), float(v), float(a)


def evaluate(law, params, t, effort=False):
    if law == "trapeze":
        return trapeze(params, t, effort)
    if law == "profil":
        return profile(params, t, effort)
    raise ValueError(law)
