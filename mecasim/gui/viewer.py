"""Vue 3D (PyVista / VTK) : affichage des pièces, sélection de faces, symboles de liaisons."""
from __future__ import annotations

import numpy as np
from .. import qtcompat  # noqa: F401  (choix PySide6 / PyQt5)
from ..qtcompat import pos as _pos
import pyvista as pv
import vtk
from pyvistaqt import QtInteractor
from qtpy.QtCore import Signal, QObject, Qt

from ..model import Mechanism, Joint

SEL_COLORS = {1: "#e8413c", 2: "#2f7fe0"}
JOINT_COLOR = "#f2c200"
MOTOR_COLOR = "#d43fd4"
ACTIVE_COLOR = "#ff6a00"


def _faces_array(tris):
    return np.hstack([np.full((len(tris), 1), 3), tris]).ravel()


EDGE_COLOR = "#2b2b2b"
MOVE_COLOR = "#ff7a00"

vtk.vtkMapper.SetResolveCoincidentTopologyToPolygonOffset()


def _rot(axis, ang):
    from ..solver import rotvec_to_matrix
    a = np.asarray(axis, float)
    n = np.linalg.norm(a)
    return np.eye(3) if n < 1e-12 else rotvec_to_matrix(a / n * ang)


class PickEmitter(QObject):
    picked = Signal(int, int, int, object, object)  # pièce, face, arête (-1), point, normale (global)
    moving = Signal(int)                            # pièce en cours de déplacement
    moved = Signal(int)                             # fin de déplacement à la souris


class Viewer(QtInteractor):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.mech: Mechanism | None = None
        self.emitter = PickEmitter()
        self.body_actors: dict[int, object] = {}
        self.actor_body: dict[int, int] = {}       # id(vtkActor) -> pièce
        self.body_meshes: dict[int, pv.PolyData] = {}
        self.sel_actors: dict[int, tuple] = {}     # slot -> (actor, body)
        self.joint_actors: list[tuple] = []        # (actor, body)
        self.show_joints = True
        self.opacity = 1.0
        self.active_joint = None
        self.set_background("#f4f6f9", top="#d5dde8")
        self.add_axes(interactive=False, line_width=2)
        self.enable_anti_aliasing("ssaa") if hasattr(self, "enable_anti_aliasing") else None
        self.overlay = {}                # nom -> (actor, mesh)
        self.traj_actor = None
        self.point_vel = None            # {nom: (nt,3)} vitesses des points suivis
        self.vel_scale = 0.0
        self.frame = 0
        self.show_vel = True
        self.show_traj = True
        self.edge_actors: dict[int, object] = {}
        self.edge_meshes: dict[int, pv.PolyData] = {}
        self.pick_mode = "auto"          # auto | faces | aretes
        self.move_mode = False
        self.move_body = None
        self._press = None
        self._drag = None
        self.picker = vtk.vtkCellPicker()
        self.picker.SetTolerance(0.0005)
        self.picker.PickFromListOn()
        self.epicker = vtk.vtkCellPicker()
        self.epicker.SetTolerance(0.004)
        self.epicker.PickFromListOn()

    # ------------------------------------------------------------ pièces
    def set_mechanism(self, mech: Mechanism, reset_camera=True):
        self.mech = mech
        for a in list(self.body_actors.values()) + list(self.edge_actors.values()):
            self.remove_actor(a, render=False)
        self.body_actors.clear()
        self.edge_actors.clear()
        self.edge_meshes.clear()
        self.picker.InitializePickList()
        self.epicker.InitializePickList()
        self._drag = None
        self.actor_body.clear()
        self.body_meshes.clear()
        self.clear_selection(render=False)
        for k, b in enumerate(mech.bodies):
            mesh = pv.PolyData(b.vertices.astype(float), _faces_array(b.triangles))
            mesh.cell_data["face"] = b.tri_face
            mesh = mesh.compute_normals(split_vertices=True, feature_angle=35, auto_orient_normals=False,
                                        consistent_normals=False)
            self.body_meshes[k] = mesh
            actor = self.add_mesh(mesh, color=b.color, smooth_shading=True, specular=0.3,
                                  show_scalar_bar=False, scalars=None, render=False, name=f"body{k}")
            actor.user_matrix = b.matrix()
            actor.SetVisibility(b.visible)
            actor.prop.opacity = self.opacity
            self.body_actors[k] = actor
            self.actor_body[id(actor)] = k
            self.picker.AddPickList(actor)
            if b.edge_points is not None and len(b.edge_segments):
                em = pv.PolyData(b.edge_points.astype(float),
                                 lines=np.hstack([np.full((len(b.edge_segments), 1), 2), b.edge_segments]).ravel())
                em.cell_data["edge"] = b.seg_edge
                ea = self.add_mesh(em, color=EDGE_COLOR, line_width=1.5, render=False, name=f"edges{k}",
                                   show_scalar_bar=False, scalars=None)
                ea.user_matrix = b.matrix()
                ea.SetVisibility(b.visible)
                self.edge_meshes[k] = em
                self.edge_actors[k] = ea
                self.epicker.AddPickList(ea)
        self.update_joints(render=False)
        if reset_camera:
            self.view_isometric()
            self.reset_camera()
        self.render()

    def refresh_colors(self):
        for k, a in self.body_actors.items():
            b = self.mech.bodies[k]
            a.prop.color = b.color
            a.SetVisibility(b.visible)
            a.prop.opacity = self.opacity
        for k, a in self.edge_actors.items():
            a.SetVisibility(self.mech.bodies[k].visible)
            a.prop.color = MOVE_COLOR if (self.move_mode and k == self.move_body) else EDGE_COLOR
            a.prop.line_width = 3.0 if (self.move_mode and k == self.move_body) else 1.5
        self.render()

    def update_poses(self, render=True):
        if not self.mech:
            return
        for k, a in self.body_actors.items():
            a.user_matrix = self.mech.bodies[k].matrix()
        for k, a in self.edge_actors.items():
            a.user_matrix = self.mech.bodies[k].matrix()
        for slot, (a, bk) in self.sel_actors.items():
            a.user_matrix = self.mech.bodies[bk].matrix()
        for a, bk in self.joint_actors:
            a.user_matrix = self.mech.bodies[bk].matrix()
        self.update_overlay()
        if render:
            self.render()

    # ------------------------------------------------------------ éléments (efforts, ressorts, vitesses)
    def _set_overlay(self, name, meshes, color):
        if name not in self.overlay:
            m = pv.PolyData()
            a = self.add_mesh(pv.Sphere(radius=1e-9), color=color, render=False, name=f"ov_{name}",
                              show_scalar_bar=False, scalars=None, pickable=False)
            self.overlay[name] = (a, None)
        a, _ = self.overlay[name]
        if not meshes:
            a.SetVisibility(False)
            return
        out = meshes[0]
        for mm in meshes[1:]:
            out = out.merge(mm)
        if not isinstance(out, pv.PolyData):
            out = out.extract_surface()
        a.mapper.SetInputData(out)
        a.SetVisibility(True)

    def update_overlay(self):
        if not self.mech:
            return
        size = self.mech.size()
        B = self.mech.bodies
        springs, forces, vels = [], [], []
        for e in self.mech.springs:
            pA, pB = B[e.bi].to_world(e.si), B[e.bj].to_world(e.sj)
            L = np.linalg.norm(pB - pA)
            if L < 1e-12:
                continue
            u = (pB - pA) / L
            e1 = np.cross(u, [0, 0, 1.0] if abs(u[2]) < 0.9 else [1.0, 0, 0])
            e1 /= np.linalg.norm(e1)
            e2 = np.cross(u, e1)
            n = 240
            th = np.linspace(0, 2 * np.pi * 10, n)
            ss = np.linspace(0, 1, n)
            r = 0.02 * size
            pts = pA + np.outer(ss * L, u) + r * (np.outer(np.cos(th), e1) + np.outer(np.sin(th), e2))
            pts[:8] = pA + np.outer(ss[:8] * L, u)
            pts[-8:] = pA + np.outer(ss[-8:] * L, u)
            springs.append(pv.Spline(pts, n).tube(radius=0.003 * size))
        for f in self.mech.forces:
            b = B[f.body]
            P = b.to_world(f.s)
            for vec, sc in ((b.R @ f.F if f.local else f.F, 0.18), (b.R @ f.M if f.local else f.M, 0.12)):
                n = np.linalg.norm(vec)
                if n > 0:
                    forces.append(pv.Arrow(start=P - vec / n * sc * size, direction=vec / n, scale=sc * size,
                                           tip_radius=0.12, shaft_radius=0.035))
            forces.append(pv.Sphere(radius=0.012 * size, center=P))
        if self.show_vel and self.point_vel and self.vel_scale > 0:
            for p in self.mech.points:
                if p.name in self.point_vel and self.frame < len(self.point_vel[p.name]):
                    v = self.point_vel[p.name][self.frame]
                    n = np.linalg.norm(v)
                    if n > 1e-12:
                        P = B[p.body].to_world(p.s)
                        vels.append(pv.Arrow(start=P, direction=v / n, scale=n * self.vel_scale,
                                             tip_radius=0.1, shaft_radius=0.03))
        self._set_overlay("ressorts", springs, "#2a9d5c")
        self._set_overlay("efforts", forces, "#d62828")
        self._set_overlay("vitesses", vels, "#1f5fd1")

    def set_trajectories(self, trajs, vel=None):
        if self.traj_actor is not None:
            self.remove_actor(self.traj_actor, render=False)
            self.traj_actor = None
        self.point_vel = vel
        self.vel_scale = 0.0
        if vel:
            vmax = max((np.max(np.linalg.norm(v, axis=1)) for v in vel.values() if len(v)), default=0)
            self.vel_scale = 0.15 * self.mech.size() / vmax if vmax > 1e-12 else 0.0
        lines = []
        if trajs and self.show_traj:
            for name, P in trajs.items():
                pt = next((p for p in self.mech.points if p.name == name), None)
                if pt is not None and pt.show_traj and len(P) > 1:
                    lines.append(pv.lines_from_points(P))
        if lines:
            m = lines[0]
            for l in lines[1:]:
                m = m.merge(l)
            self.traj_actor = self.add_mesh(m, color="#7b2cbf", line_width=2.5, render=False, name="traj",
                                            pickable=False, show_scalar_bar=False, scalars=None)
        self.update_overlay()
        self.render()

    # ------------------------------------------------------------ sélection
    def _display_xy(self, pos):
        dpr = self.devicePixelRatioF() if hasattr(self, "devicePixelRatioF") else 1.0
        h = self.ren_win.GetSize()[1]
        return int(round(pos.x() * dpr)), int(round(h - pos.y() * dpr - 1))

    def pick_at(self, pos):
        """Renvoie (pièce, face, arête ou -1, point, normale) sous le curseur, ou None."""
        if not self.mech:
            return None
        x, y = self._display_xy(pos)
        cam = np.array(self.camera.position)
        face_hit = None
        if True:   # les faces servent aussi à détecter les arêtes masquées
            self.picker.Pick(x, y, 0, self.renderer)
            k = self._actor_index(self.picker.GetActor(), self.body_actors)
            cid = self.picker.GetCellId()
            if k is not None and cid >= 0:
                p = np.array(self.picker.GetPickPosition())
                face = int(self.body_meshes[k].cell_data["face"][cid])
                face_hit = (k, face, -1, p, np.array(self.picker.GetPickNormal()))
        if self.pick_mode in ("auto", "aretes") and self.edge_actors:
            self.epicker.Pick(x, y, 0, self.renderer)
            k = self._actor_index(self.epicker.GetActor(), self.edge_actors)
            cid = self.epicker.GetCellId()
            if k is not None and cid >= 0:
                p = np.array(self.epicker.GetPickPosition())
                # arête cachée derrière une face : on garde la face
                tol = 0.01 * self.mech.size()
                if face_hit is None or np.linalg.norm(p - cam) <= np.linalg.norm(face_hit[3] - cam) + tol:
                    edge = int(self.edge_meshes[k].cell_data["edge"][cid])
                    return (k, -1, edge, p, np.zeros(3))
        if self.pick_mode == "aretes":
            return None
        return face_hit

    @staticmethod
    def _actor_index(actor, table):
        if actor is None:
            return None
        addr = actor.GetAddressAsString("vtkActor")
        for k, a in table.items():
            if a is actor or a.GetAddressAsString("vtkActor") == addr:
                return k
        return None

    # --- événements souris Qt (les observateurs VTK ne reçoivent pas le relâchement du bouton)
    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self._press = _pos(ev)
            if self.move_mode and self.mech:
                hit = self.pick_at(_pos(ev))
                if hit is not None:
                    k = hit[0]
                    if k != self.move_body:
                        self.move_body = k
                        self.refresh_colors()
                    self._drag = dict(body=k, P=hit[3].copy(), pos=_pos(ev), moved=False)
                    self.emitter.moving.emit(k)
                    ev.accept()
                    return
        super().mousePressEvent(ev)

    def mouseMoveEvent(self, ev):
        if self._drag is not None:
            self._drag_to(ev)
            ev.accept()
            return
        super().mouseMoveEvent(ev)

    def mouseReleaseEvent(self, ev):
        if self._drag is not None:
            d, self._drag = self._drag, None
            self._press = None
            if d["moved"]:
                self.emitter.moved.emit(d["body"])
            ev.accept()
            return
        super().mouseReleaseEvent(ev)
        if ev.button() == Qt.LeftButton and self._press is not None:
            dp = _pos(ev) - self._press
            self._press = None
            if abs(dp.x()) + abs(dp.y()) <= 4:
                hit = self.pick_at(_pos(ev))
                if hit is not None:
                    self.emitter.picked.emit(*hit)

    def _drag_to(self, ev):
        d = self._drag
        b = self.mech.bodies[d["body"]]
        dx = _pos(ev).x() - d["pos"].x()
        dy = _pos(ev).y() - d["pos"].y()
        if abs(dx) + abs(dy) < 1:
            return
        mods = ev.modifiers()
        cam = self.camera
        dop = np.array(cam.direction)
        up = np.array(cam.up)
        right = np.cross(dop, up)
        if mods & Qt.ShiftModifier:               # rotation libre autour du CdG
            R = _rot(up, dx * 0.01) @ _rot(right, dy * 0.01)
            b.R = R @ b.R
        elif mods & Qt.ControlModifier:           # rotation autour de l'axe de visée
            b.R = _rot(dop, -dx * 0.01) @ b.R
        else:                                     # translation dans le plan de l'écran
            ren = self.renderer
            ren.SetWorldPoint(*d["P"], 1.0)
            ren.WorldToDisplay()
            z = ren.GetDisplayPoint()[2]
            x, y = self._display_xy(_pos(ev))
            ren.SetDisplayPoint(x, y, z)
            ren.DisplayToWorld()
            W = np.array(ren.GetWorldPoint())
            P = W[:3] / (W[3] if abs(W[3]) > 1e-12 else 1.0)
            b.r = b.r + (P - d["P"])
            d["P"] = P
        d["pos"] = _pos(ev)
        d["moved"] = True
        self.update_poses()

    def highlight(self, slot, body, face, edge=-1):
        self.clear_selection(slot, render=False)
        if edge is not None and edge >= 0 and body in self.edge_meshes:
            mesh = self.edge_meshes[body]
            ids = np.where(mesh.cell_data["edge"] == edge)[0]
            if len(ids) == 0:
                return
            sub = mesh.extract_cells(ids)
            a = self.add_mesh(sub, color=SEL_COLORS.get(slot, "#e8413c"), line_width=6, render=False,
                              name=f"sel{slot}", show_scalar_bar=False, scalars=None, pickable=False)
            a.user_matrix = self.mech.bodies[body].matrix()
            self.sel_actors[slot] = (a, body)
            self.render()
            return
        mesh = self.body_meshes[body]
        ids = np.where(mesh.cell_data["face"] == face)[0]
        if len(ids) == 0:
            return
        sub = mesh.extract_cells(ids)
        a = self.add_mesh(sub, color=SEL_COLORS.get(slot, "#e8413c"), render=False, name=f"sel{slot}",
                          show_scalar_bar=False, scalars=None, pickable=False)
        m = a.GetMapper()
        m.SetResolveCoincidentTopologyToPolygonOffset()
        m.SetRelativeCoincidentTopologyPolygonOffsetParameters(-2, -2)
        a.user_matrix = self.mech.bodies[body].matrix()
        self.sel_actors[slot] = (a, body)
        self.render()

    def clear_selection(self, slot=None, render=True):
        for s in list(self.sel_actors):
            if slot is None or s == slot:
                self.remove_actor(self.sel_actors.pop(s)[0], render=False)
        if render:
            self.render()

    # ------------------------------------------------------------ liaisons
    def set_active_joint(self, idx):
        self.active_joint = idx
        self.update_joints()

    def update_joints(self, render=True):
        for a, _ in self.joint_actors:
            self.remove_actor(a, render=False)
        self.joint_actors.clear()
        if not self.mech or not self.show_joints:
            if render:
                self.render()
            return
        size = 0.07 * self.mech.size()
        for k, j in enumerate(self.mech.joints):
            glyph = joint_glyph(j, size)
            # repère liaison -> repère pièce i
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = j.Ai, j.si
            glyph = glyph.transform(T, inplace=False)
            col = ACTIVE_COLOR if k == self.active_joint else (MOTOR_COLOR if j.motor else JOINT_COLOR)
            a = self.add_mesh(glyph, color=col, render=False, name=f"joint{k}", show_scalar_bar=False,
                              scalars=None, pickable=False, opacity=0.9)
            a.user_matrix = self.mech.bodies[j.bi].matrix()
            self.joint_actors.append((a, j.bi))
        for k, p in enumerate(self.mech.points):
            a = self.add_mesh(pv.Sphere(radius=0.15 * size, center=p.s), color="#7b2cbf", render=False,
                              name=f"pt{k}", show_scalar_bar=False, scalars=None, pickable=False)
            a.user_matrix = self.mech.bodies[p.body].matrix()
            self.joint_actors.append((a, p.body))
        self.update_overlay()
        if render:
            self.render()

    def frame_view(self):
        self.reset_camera()
        self.render()


def joint_glyph(j: Joint, s: float) -> pv.PolyData:
    """Symbole simplifié de la liaison, dans le repère de la liaison (z = axe)."""
    t = j.jtype
    z = (0, 0, 1)
    parts = []
    arrow = pv.Arrow(start=(0, 0, 0), direction=z, scale=1.6 * s, tip_radius=0.12, shaft_radius=0.04)
    if t in ("pivot", "helicoidale"):
        parts.append(pv.Cylinder(center=(0, 0, 0), direction=z, radius=0.35 * s, height=1.0 * s))
        if t == "helicoidale":
            th = np.linspace(0, 6 * np.pi, 200)
            pts = np.column_stack([0.42 * s * np.cos(th), 0.42 * s * np.sin(th), np.linspace(-0.5 * s, 0.5 * s, 200)])
            parts.append(pv.Spline(pts, 200).tube(radius=0.04 * s))
    elif t == "glissiere":
        parts.append(pv.Box(bounds=(-0.3 * s, 0.3 * s, -0.3 * s, 0.3 * s, -0.7 * s, 0.7 * s)))
    elif t == "pivot_glissant":
        parts.append(pv.Cylinder(center=(0, 0, 0), direction=z, radius=0.22 * s, height=1.6 * s))
    elif t == "rotule":
        parts.append(pv.Sphere(radius=0.4 * s))
    elif t == "rotule_doigt":
        parts.append(pv.Sphere(radius=0.4 * s))
        parts.append(pv.Cylinder(center=(0.55 * s, 0, 0), direction=(1, 0, 0), radius=0.08 * s, height=0.5 * s))
    elif t == "appui_plan":
        parts.append(pv.Box(bounds=(-0.7 * s, 0.7 * s, -0.7 * s, 0.7 * s, -0.04 * s, 0.04 * s)))
    elif t == "lineaire_annulaire":
        parts.append(pv.Cylinder(center=(0, 0, 0), direction=z, radius=0.45 * s, height=0.1 * s))
        parts.append(pv.Sphere(radius=0.25 * s))
    elif t == "lineaire_rectiligne":
        parts.append(pv.Box(bounds=(-0.7 * s, 0.7 * s, -0.7 * s, 0.7 * s, -0.04 * s, 0.04 * s)))
        parts.append(pv.Cylinder(center=(0, 0, 0.12 * s), direction=(1, 0, 0), radius=0.08 * s, height=1.4 * s))
    elif t == "ponctuelle":
        parts.append(pv.Box(bounds=(-0.6 * s, 0.6 * s, -0.6 * s, 0.6 * s, -0.04 * s, 0.04 * s)))
        parts.append(pv.Sphere(radius=0.2 * s, center=(0, 0, 0.2 * s)))
    elif t == "encastrement":
        parts.append(pv.Box(bounds=(-0.35 * s, 0.35 * s, -0.35 * s, 0.35 * s, -0.35 * s, 0.35 * s)))
    parts.append(arrow)
    out = parts[0]
    for p in parts[1:]:
        out = out.merge(p)
    return out.extract_surface() if not isinstance(out, pv.PolyData) else out
