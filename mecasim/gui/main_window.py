"""Fenêtre principale de MecaSim."""
from __future__ import annotations

import os
import time
import traceback

import numpy as np
from .. import qtcompat  # noqa: F401  (choix PySide6 / PyQt5)
from qtpy.QtCore import Qt, QTimer, QUrl
from qtpy.QtGui import QAction, QKeySequence
from qtpy.QtWidgets import (QMainWindow, QDockWidget, QTreeWidget, QTreeWidgetItem, QFileDialog,
                               QMessageBox, QMenu, QProgressDialog, QTextBrowser, QApplication,
                               QScrollArea)

from ..cad import load_step
from ..model import Mechanism, JOINT_TYPES, n_ddl
from ..joints import Selection, build_joint, JointError
from ..solver import Solver
from .viewer import Viewer
from .panels import (JointPanel, BodyDialog, SimPanel, MovePanel, ElementPanel, GravityDialog, CouplingDialog,
                     FrameDialog, JointPositionDialog)
from .curves import CurvesPanel
from ..dynamics import Dynamics
from ..results import compute as compute_results
from ..model import TrackedPoint, ExtForce, Spring
from ..joints import get_point
from ..solver import rotvec_to_matrix

APP = "MecaSim"


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.mech = Mechanism()
        self.traj = None
        self.results = None
        self.state0 = None
        self.dirty = False
        self.resize(1500, 950)

        self.viewer = Viewer(self)
        self.setCentralWidget(self.viewer)
        self.viewer.emitter.picked.connect(self.on_pick)

        # --- arbre du modèle
        self.tree = QTreeWidget()
        self.tree.setHeaderLabels(["Élément", "Détail"])
        self.tree.setColumnWidth(0, 190)
        self.tree.setContextMenuPolicy(Qt.CustomContextMenu)
        self.tree.customContextMenuRequested.connect(self.tree_menu)
        self.tree.itemDoubleClicked.connect(self.tree_double)
        self.tree.itemChanged.connect(self.tree_changed)
        self.tree.currentItemChanged.connect(self.tree_current)
        d = QDockWidget("Modèle", self)
        d.setWidget(self.tree)
        d.setObjectName("modele")
        self.addDockWidget(Qt.LeftDockWidgetArea, d)
        self.model_dock = d

        # --- panneau liaison
        self.jpanel = JointPanel()
        sc = QScrollArea()
        sc.setWidgetResizable(True)
        sc.setWidget(self.jpanel)
        self.jdock = QDockWidget("Liaison", self)
        self.jdock.setObjectName("liaison")
        self.jdock.setWidget(sc)
        self.addDockWidget(Qt.RightDockWidgetArea, self.jdock)
        self.jdock.hide()
        self.jpanel.accepted.connect(self.joint_accept)
        self.jpanel.cancelled.connect(self.joint_close)
        self.jpanel.pick_mode.currentIndexChanged.connect(
            lambda _: setattr(self.viewer, "pick_mode", self.jpanel.pick_mode.currentData()))

        # --- panneau éléments (points suivis, efforts, ressorts)
        self.epanel = ElementPanel()
        sc2 = QScrollArea()
        sc2.setWidgetResizable(True)
        sc2.setWidget(self.epanel)
        self.edock = QDockWidget("Élément", self)
        self.edock.setObjectName("element")
        self.edock.setWidget(sc2)
        self.addDockWidget(Qt.RightDockWidgetArea, self.edock)
        self.edock.hide()
        self.epanel.accepted.connect(self.element_accept)
        self.epanel.cancelled.connect(self.element_close)
        self.epanel.use_length.connect(self.element_use_length)

        # --- panneau déplacement
        self.mpanel = MovePanel()
        self.mdock = QDockWidget("Déplacer", self)
        self.mdock.setObjectName("deplacer")
        self.mdock.setWidget(self.mpanel)
        self.addDockWidget(Qt.RightDockWidgetArea, self.mdock)
        self.mdock.hide()
        self.mdock.visibilityChanged.connect(lambda v: None if v else self.move_close())
        self.mpanel.step.connect(self.move_step)
        self.mpanel.body_changed.connect(self.move_select)
        self.mpanel.mouse_toggled.connect(lambda on: (setattr(self.viewer, "move_mode", on),
                                                      self.viewer.refresh_colors()))
        self.mpanel.reset_import.connect(self.move_reset_import)
        self.mpanel.closed.connect(self.move_close)
        self.viewer.emitter.moving.connect(self.move_select_from_view)
        self.viewer.emitter.moved.connect(self.move_done)

        # --- résultats
        self.out = QTextBrowser()
        self.out.setOpenExternalLinks(True)
        d2 = QDockWidget("Résultats", self)
        d2.setObjectName("resultats")
        d2.setWidget(self.out)
        self.addDockWidget(Qt.RightDockWidgetArea, d2)
        self.res_dock = d2

        # --- simulation
        self.sim = SimPanel()
        d3 = QDockWidget("Calcul", self)
        d3.setObjectName("simulation")
        d3.setWidget(self.sim)
        self.addDockWidget(Qt.LeftDockWidgetArea, d3)
        self.splitDockWidget(self.model_dock, d3, Qt.Vertical)
        from qtpy.QtWidgets import QToolBar
        atb = QToolBar("Animation", self)
        atb.setObjectName("animation")
        atb.setMovable(False)
        atb.addWidget(self.sim.anim)
        self.addToolBar(Qt.BottomToolBarArea, atb)
        self.sim.assemble.connect(self.assemble)
        self.sim.analyse.connect(self.analyse)
        self.sim.compute.connect(self.compute)
        self.sim.reset.connect(self.reset_positions)
        self.sim.play_toggled.connect(self.play)
        self.sim.frame_changed.connect(self.show_frame)
        self.sim.setstart.clicked.connect(self.set_start)
        self.curves = CurvesPanel()
        self.cdock = QDockWidget("Courbes", self)
        self.cdock.setObjectName("courbes")
        self.cdock.setWidget(self.curves)
        self.addDockWidget(Qt.BottomDockWidgetArea, self.cdock)
        self.cdock.hide()
        self.curves.time_clicked.connect(self.goto_time)
        self.resizeDocks([self.model_dock, d3], [520, 260], Qt.Vertical)
        self.resizeDocks([self.model_dock], [330], Qt.Horizontal)
        self.resizeDocks([self.res_dock], [400], Qt.Horizontal)
        self.timer = QTimer(self)
        self.timer.setInterval(30)
        self.timer.timeout.connect(self.tick)
        self.play_t0 = 0.0

        self._menus()
        self.refresh_tree()
        self.update_title()
        self.statusBar().showMessage("Importer un fichier STEP pour commencer (Fichier ▸ Importer STEP).")
        self.out.setHtml(WELCOME)

    # ================================================================ menus
    def _menus(self):
        mb = self.menuBar()
        m = mb.addMenu("&Fichier")
        self._act(m, "Nouveau projet", self.new_project, QKeySequence.New)
        self._act(m, "Ouvrir un projet…", self.open_project, QKeySequence.Open)
        self._act(m, "Importer un fichier STEP…", self.import_step, "Ctrl+I")
        m.addSeparator()
        self._act(m, "Enregistrer", self.save, QKeySequence.Save)
        self._act(m, "Enregistrer sous…", self.save_as, QKeySequence.SaveAs)
        m.addSeparator()
        self._act(m, "Quitter", self.close, QKeySequence.Quit)
        m = mb.addMenu("&Liaisons")
        self._act(m, "Nouvelle liaison…", self.new_joint, "Ctrl+L")
        self._act(m, "Engrenage / couplage entre deux liaisons…", self.new_coupling, "Ctrl+G")
        m = mb.addMenu("&Pièces")
        self._act(m, "Déplacer une pièce…", self.move_open, "Ctrl+D")
        self._act(m, "Repère général (ordre et sens des axes)…", self.edit_frame)
        m = mb.addMenu("C&hargements")
        self._act(m, "Pesanteur…", self.edit_gravity)
        self._act(m, "Effort extérieur…", lambda: self.new_element("force"))
        self._act(m, "Ressort – amortisseur…", lambda: self.new_element("spring"))
        m = mb.addMenu("&Calcul")
        self._act(m, "Assembler", self.assemble, "F5")
        self._act(m, "Mobilité / hyperstatisme", self.analyse, "F6")
        self._act(m, "Calculer le mouvement", self.compute, "F9")
        self._act(m, "Revenir à la position initiale", self.reset_positions)
        m.addSeparator()
        self._act(m, "Positionner une liaison…", self.position_joint, "Ctrl+K")
        self._act(m, "Définir la position affichée comme position de départ", self.set_start)
        m = mb.addMenu("&Résultats")
        self._act(m, "Ajouter un point suivi…", lambda: self.new_element("point"), "Ctrl+P")
        self._act(m, "Courbes", lambda: (self.cdock.show(), self.cdock.raise_()), "F7")
        self._act(m, "Exporter les résultats (CSV)…", self.curves.export_csv)
        a = self._act(m, "Trajectoires des points suivis", self.toggle_traj)
        a.setCheckable(True)
        a.setChecked(True)
        a = self._act(m, "Vecteurs vitesse des points suivis", self.toggle_vel)
        a.setCheckable(True)
        a.setChecked(True)
        m = mb.addMenu("&Affichage")
        self._act(m, "Vue isométrique", lambda: (self.viewer.view_isometric(), self.viewer.reset_camera()), "0")
        self._act(m, "Vue de face (XZ)", lambda: self.viewer.view_xz(), "1")
        self._act(m, "Vue de dessus (XY)", lambda: self.viewer.view_xy(), "7")
        self._act(m, "Vue de droite (YZ)", lambda: self.viewer.view_yz(), "3")
        self._act(m, "Tout afficher", self.viewer.frame_view, "F")
        a = self._act(m, "Symboles des liaisons", self.toggle_joints)
        a.setCheckable(True)
        a.setChecked(True)
        a = self._act(m, "Pièces transparentes", self.toggle_transparent, "T")
        a.setCheckable(True)
        m = mb.addMenu("&Aide")
        self._act(m, "Mode d'emploi", lambda: (self.out.setHtml(WELCOME), self.res_dock.show()), "F1")
        self._act(m, "À propos de MecaSim…", self.about)
        a = QAction("À &propos", self)
        a.triggered.connect(self.about)
        mb.addAction(a)
        tb = self.addToolBar("Principal")
        tb.setObjectName("tb")
        for txt, fn in (("Importer STEP", self.import_step), ("Déplacer", self.move_open),
                        ("Nouvelle liaison", self.new_joint),
                        ("Assembler", self.assemble), ("Mobilité", self.analyse),
                        ("Point suivi", lambda: self.new_element("point")),
                        ("Effort", lambda: self.new_element("force")),
                        ("Calculer", self.compute), ("Courbes", lambda: (self.cdock.show(), self.cdock.raise_())),
                        ("Enregistrer", self.save)):
            tb.addAction(txt, fn)

    def _act(self, menu, text, fn, sc=None):
        a = QAction(text, self)
        if sc:
            a.setShortcut(sc)
        a.triggered.connect(fn)
        menu.addAction(a)
        return a

    def about(self):
        from .. import __version__
        import os
        ico = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "resources", "icone.png")
        QMessageBox.about(self, "À propos de MecaSim",
                          f"<p><img src='{QUrl.fromLocalFile(ico).toString()}' width='96' height='96'></p>"
                          f"<h3>MecaSim {__version__}</h3>"
                          "<p>Assemblage de pièces STEP par liaisons mécaniques, analyse de mobilité et "
                          "d'hyperstatisme, cinématique, statique et dynamique.</p>"
                          "<p><b>Application développée par Frédéric BOUDIE</b></p>")

    def toggle_traj(self, on):
        self.viewer.show_traj = on
        if self.results:
            self.viewer.set_trajectories(self.results.traj_points, self.results.vel_points)

    def toggle_vel(self, on):
        self.viewer.show_vel = on
        self.viewer.update_overlay()
        self.viewer.render()

    def toggle_joints(self, on):
        self.viewer.show_joints = on
        self.viewer.update_joints()

    def toggle_transparent(self, on):
        self.viewer.opacity = 0.35 if on else 1.0
        self.viewer.refresh_colors()

    def update_title(self):
        p = self.mech.project_path
        self.setWindowTitle(f"{APP} – {os.path.basename(p) if p else 'sans titre'}{' *' if self.dirty else ''}")

    def changed(self, geometry=True):
        self.dirty = True
        if geometry:
            self.invalidate_traj()
        self.update_title()

    def invalidate_traj(self):
        self.traj = None
        if self.results is not None:
            self.results = None
            self.curves.clear()
            self.viewer.set_trajectories(None)
        self.sim.play.setChecked(False)
        self.sim.slider.setEnabled(False)
        self.sim.tlabel.setText("t = —")

    # ================================================================ fichiers
    def maybe_save(self):
        if not self.dirty:
            return True
        r = QMessageBox.question(self, APP, "Enregistrer les modifications du projet ?",
                                 QMessageBox.Save | QMessageBox.Discard | QMessageBox.Cancel)
        if r == QMessageBox.Save:
            return self.save()
        return r == QMessageBox.Discard

    def closeEvent(self, e):
        if self.maybe_save():
            self.viewer.close()
            e.accept()
        else:
            e.ignore()

    def new_project(self):
        if not self.maybe_save():
            return
        self.mech = Mechanism()
        self.invalidate_traj()
        self.viewer.set_mechanism(self.mech)
        self.joint_close()
        self.dirty = False
        self.refresh_tree()
        self.update_title()

    def import_step(self):
        paths, _ = QFileDialog.getOpenFileNames(self, "Importer STEP", "", "STEP (*.step *.stp *.STEP *.STP)")
        if not paths:
            return
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            n = 0
            for p in paths:
                n += len(self.mech.add_step(p, load_step(p)))
        except Exception as e:
            QApplication.restoreOverrideCursor()
            QMessageBox.critical(self, APP, f"Erreur d'import :\n{e}")
            return
        QApplication.restoreOverrideCursor()
        self.viewer.set_mechanism(self.mech)
        self.changed()
        self.refresh_tree()
        self.statusBar().showMessage(f"{n} pièce(s) importée(s). La première pièce est déclarée fixe (bâti) ; "
                                     f"clic droit dans l'arbre pour changer.", 10000)

    def open_project(self):
        if not self.maybe_save():
            return
        p, _ = QFileDialog.getOpenFileName(self, "Ouvrir un projet", "", "Projet MecaSim (*.mecasim *.json)")
        if p:
            self.load_project(p)

    def load_project(self, p):
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            self.mech = Mechanism.load(p, load_step)
        except Exception as e:
            QApplication.restoreOverrideCursor()
            QMessageBox.critical(self, APP, f"Impossible d'ouvrir le projet :\n{e}")
            return
        QApplication.restoreOverrideCursor()
        self.invalidate_traj()
        self.viewer.set_mechanism(self.mech)
        self.sim.T.setValue(self.mech.sim.get("duree", 1.0))
        self.sim.N.setValue(self.mech.sim.get("pas", 200))
        kd = (self.mech.sim.get("type", "cinematique"), self.mech.sim.get("inertie", True))
        for i in range(self.sim.kind.count()):
            if tuple(self.sim.kind.itemData(i)) == kd:
                self.sim.kind.setCurrentIndex(i)
        self.joint_close()
        self.dirty = False
        self.refresh_tree()
        self.update_title()

    def save(self):
        if not self.mech.project_path:
            return self.save_as()
        kind, inertia = self.sim.kind.currentData()
        self.mech.sim.update(duree=self.sim.T.value(), pas=self.sim.N.value(), type=kind, inertie=inertia)
        self.mech.save(self.mech.project_path)
        self.dirty = False
        self.update_title()
        self.statusBar().showMessage("Projet enregistré.", 4000)
        return True

    def save_as(self):
        p, _ = QFileDialog.getSaveFileName(self, "Enregistrer le projet", "mecanisme.mecasim",
                                           "Projet MecaSim (*.mecasim)")
        if not p:
            return False
        self.mech.project_path = p
        return self.save()

    # ================================================================ arbre
    def refresh_tree(self):
        self.tree.blockSignals(True)
        self.tree.clear()
        rb = QTreeWidgetItem(self.tree, [f"Pièces ({len(self.mech.bodies)})", ""])
        for k, b in enumerate(self.mech.bodies):
            it = QTreeWidgetItem(rb, [b.name, f"{'BÂTI · ' if b.fixed else ''}{b.mass:.3f} kg"])
            it.setData(0, Qt.UserRole, ("body", k))
            it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
            it.setCheckState(0, Qt.Checked if b.visible else Qt.Unchecked)
            it.setToolTip(0, "Case = visibilité ; double-clic = propriétés ; clic droit = menu")
            from qtpy.QtGui import QColor, QBrush
            it.setForeground(1, QBrush(QColor("#b05000" if b.fixed else "#555")))
        rj = QTreeWidgetItem(self.tree, [f"Liaisons ({len(self.mech.joints)})", ""])
        for k, j in enumerate(self.mech.joints):
            bi, bj = self.mech.bodies[j.bi].name, self.mech.bodies[j.bj].name
            it = QTreeWidgetItem(rj, [j.name, f"{j.type_label} · {bi} / {bj}" + (" · moteur" if j.motor else "")])
            it.setData(0, Qt.UserRole, ("joint", k))
            it.setToolTip(1, it.text(1))
        for k, c in enumerate(self.mech.couplings):
            J = self.mech.joints
            it = QTreeWidgetItem(rj, [c.name, f"Couplage · {J[c.j_in].name} ({c.dof_in}) → {J[c.j_out].name} "
                                              f"({c.dof_out}) · k = {c.k:g}"])
            it.setData(0, Qt.UserRole, ("coupling", k))
            it.setToolTip(1, it.text(1))
        rc = QTreeWidgetItem(self.tree, ["Chargements", ""])
        g = self.mech.gravity
        it = QTreeWidgetItem(rc, ["Pesanteur", ("g = (" + ", ".join(f"{v:g}" for v in g) + ") m/s²")
                                  if self.mech.gravity_on else "désactivée"])
        it.setData(0, Qt.UserRole, ("gravity", 0))
        B = self.mech.bodies
        for k, f in enumerate(self.mech.forces):
            it = QTreeWidgetItem(rc, [f.name, f"sur {B[f.body].name} · F=({', '.join(f'{v:g}' for v in f.F)}) N"])
            it.setData(0, Qt.UserRole, ("force", k))
        for k, e in enumerate(self.mech.springs):
            it = QTreeWidgetItem(rc, [e.name, f"{B[e.bi].name} – {B[e.bj].name} · k={e.k / 1e3:g} N/mm"])
            it.setData(0, Qt.UserRole, ("spring", k))
        rp = QTreeWidgetItem(self.tree, [f"Points suivis ({len(self.mech.points)})", ""])
        for k, p in enumerate(self.mech.points):
            it = QTreeWidgetItem(rp, [p.name, f"sur {B[p.body].name}"])
            it.setData(0, Qt.UserRole, ("point", k))
        self.tree.expandAll()
        self.tree.blockSignals(False)

    def tree_item(self, it):
        return it.data(0, Qt.UserRole) if it else None

    def tree_changed(self, it, col):
        d = self.tree_item(it)
        if d and d[0] == "body":
            self.mech.bodies[d[1]].visible = it.checkState(0) == Qt.Checked
            self.viewer.refresh_colors()

    def tree_current(self, it, _):
        d = self.tree_item(it)
        self.viewer.set_active_joint(d[1] if d and d[0] == "joint" else None)

    def tree_double(self, it, _):
        d = self.tree_item(it)
        if not d:
            return
        if d[0] == "body":
            self.edit_body(d[1])
        elif d[0] == "joint":
            self.edit_joint(d[1])
        elif d[0] == "gravity":
            self.edit_gravity()
        elif d[0] == "coupling":
            self.edit_coupling(d[1])
        else:
            self.edit_element(d[0], d[1])

    def tree_menu(self, pos):
        it = self.tree.itemAt(pos)
        d = self.tree_item(it)
        menu = QMenu(self)
        if d and d[0] == "body":
            k = d[1]
            b = self.mech.bodies[k]
            menu.addAction("Propriétés…", lambda: self.edit_body(k))
            menu.addAction("Déplacer…", lambda: self.move_open(k))
            menu.addAction("Libérer (pièce mobile)" if b.fixed else "Déclarer fixe (bâti)", lambda: self.toggle_fixed(k))
            menu.addAction("Afficher seule", lambda: self.isolate(k))
            menu.addAction("Tout afficher", lambda: self.isolate(None))
            menu.addSeparator()
            menu.addAction("Supprimer la pièce", lambda: self.delete_body(k))
        elif d and d[0] == "joint":
            k = d[1]
            menu.addAction("Modifier…", lambda: self.edit_joint(k))
            menu.addAction("Supprimer la liaison", lambda: self.delete_joint(k))
        elif d and d[0] in ("point", "force", "spring"):
            kind, k = d
            menu.addAction("Modifier…", lambda: self.edit_element(kind, k))
            menu.addAction("Supprimer", lambda: self.delete_element(kind, k))
        elif d and d[0] == "gravity":
            menu.addAction("Modifier…", self.edit_gravity)
        elif d and d[0] == "coupling":
            k = d[1]
            menu.addAction("Modifier…", lambda: self.edit_coupling(k))
            menu.addAction("Supprimer le couplage", lambda: self.delete_coupling(k))
        else:
            menu.addAction("Importer un fichier STEP…", self.import_step)
            menu.addAction("Nouvelle liaison…", self.new_joint)
            menu.addAction("Point suivi…", lambda: self.new_element("point"))
            menu.addAction("Effort extérieur…", lambda: self.new_element("force"))
            menu.addAction("Ressort – amortisseur…", lambda: self.new_element("spring"))
        menu.exec(self.tree.viewport().mapToGlobal(pos))

    def edit_body(self, k):
        dlg = BodyDialog(self.mech.bodies[k], self)
        if dlg.exec():
            dlg.apply()
            self.viewer.refresh_colors()
            self.changed()
            self.refresh_tree()

    def toggle_fixed(self, k):
        self.mech.bodies[k].fixed = not self.mech.bodies[k].fixed
        self.changed()
        self.refresh_tree()

    def isolate(self, k):
        for i, b in enumerate(self.mech.bodies):
            b.visible = k is None or i == k
        self.viewer.refresh_colors()
        self.refresh_tree()

    def delete_body(self, k):
        if QMessageBox.question(self, APP, f"Supprimer « {self.mech.bodies[k].name} » et ses liaisons ?") \
                != QMessageBox.Yes:
            return
        self.mech.remove_body(k)
        self.viewer.set_mechanism(self.mech, reset_camera=False)
        self.joint_close()
        self.changed()
        self.refresh_tree()

    def delete_joint(self, k):
        self.mech.remove_joint(k)
        self.joint_close()
        self.viewer.update_joints()
        self.changed()
        self.refresh_tree()

    # ================================================================ liaisons
    def new_joint(self):
        if len(self.mech.bodies) < 2:
            QMessageBox.information(self, APP, "Importer au moins deux pièces.")
            return
        self.jpanel.preview_T = self.sim.T.value()
        jt = self.jpanel.jtype() or "pivot"
        self.jpanel.reset(self.mech.unique_joint_name(jt), jt)
        if not getattr(self, "_rename_connected", False):
            self.jpanel.type.currentIndexChanged.connect(self._rename_new)
            self._rename_connected = True
        self.viewer.clear_selection()
        self.move_close()
        self.element_close()
        self.viewer.pick_mode = self.jpanel.pick_mode.currentData()
        self.jdock.show()
        self.jdock.raise_()
        self.statusBar().showMessage("Cliquer l'entité 1 (face ou arête) dans la vue 3D (clic simple, sans déplacer la souris).")

    def _rename_new(self):
        if self.jpanel.editing is None:
            self.jpanel.name.setText(self.mech.unique_joint_name(self.jpanel.jtype()))

    def edit_joint(self, k):
        j = self.mech.joints[k]
        bi, bj = self.mech.bodies[j.bi].name, self.mech.bodies[j.bj].name
        self.viewer.clear_selection()
        self.jpanel.preview_T = self.sim.T.value()
        self.jpanel.load_joint(k, j, f"{bi} (repère conservé)", f"{bj} (repère conservé)")
        self.jpanel.set_slot(1)
        self.move_close()
        self.jdock.show()
        self.jdock.raise_()
        self.viewer.set_active_joint(k)
        self.statusBar().showMessage("Modifier les options, ou cliquer deux nouvelles faces pour redéfinir le repère.")

    def joint_close(self):
        self.jdock.hide()
        self.viewer.clear_selection()
        self.jpanel.slot = 0
        if getattr(self, "_rename_connected", False):
            self.jpanel.type.currentIndexChanged.disconnect(self._rename_new)
            self._rename_connected = False

    def on_pick(self, body, face, edge, p, n):
        sel = Selection(body, face, np.asarray(p), np.asarray(n), edge if edge >= 0 else None)
        desc = sel.describe(self.mech)
        if self.edock.isVisible() and self.epanel.slot in (1, 2):
            s = self.epanel.slot
            self.epanel.set_selection(s, sel, desc)
            self.viewer.highlight(s, body, face, edge)
            if s == 1 and self.epanel.ekind() == "spring":
                self.epanel.set_slot(2)
            else:
                self.epanel.set_slot(0)
            return
        if self.jdock.isVisible() and self.jpanel.slot in (1, 2):
            s = self.jpanel.slot
            self.jpanel.set_selection(s, sel, desc)
            self.viewer.highlight(s, body, face, edge)
            if s == 1:
                self.jpanel.set_slot(2)
                self.statusBar().showMessage("Cliquer l'entité 2 (sur l'autre pièce).")
            else:
                self.jpanel.set_slot(0)
                self.statusBar().showMessage("Vérifier le type puis « Créer la liaison ».")
        else:
            self.viewer.highlight(1, body, face, edge)
            self.statusBar().showMessage(f"{desc} – point ({', '.join(f'{v * 1e3:.2f}' for v in p)}) mm")

    def joint_accept(self):
        P = self.jpanel
        jt = P.jtype()
        s1, s2 = P.sel[1], P.sel[2]
        name = P.name.text().strip() or self.mech.unique_joint_name(jt)
        try:
            if P.editing is not None and (s1 is None or s2 is None):
                j = self.mech.joints[P.editing]
                j.name, j.jtype, j.pitch, j.motor = name, jt, P.pitch.value() * 1e-3, P.motor()
                j.friction = P.friction()
                if P.flip.isChecked():
                    F = np.diag([1, -1, -1])
                    j.Ai, j.Aj = j.Ai @ F, j.Aj @ F
            else:
                if s1 is None or s2 is None:
                    raise JointError("Sélectionner deux faces (une sur chaque pièce).")
                j = build_joint(self.mech, jt, s1, s2, name, flip=P.flip.isChecked(),
                                align=P.align.isChecked(), pitch=P.pitch.value() * 1e-3, motor=P.motor())
                j.friction = P.friction()
                if P.motor() is not None:
                    P.motor().value(0.0)          # validation de l'expression
                if P.editing is None:
                    self.mech.joints.append(j)
                else:
                    self.mech.joints[P.editing] = j
        except JointError as e:
            P.status.setText(str(e))
            return
        except Exception as e:
            P.status.setText(f"Erreur : {e}")
            return
        self.viewer.update_joints()
        self.changed()
        self.refresh_tree()
        msg = f"Liaison « {name} » enregistrée."
        if P.editing is None:
            self.new_joint()       # enchaîner la suivante
            self.statusBar().showMessage(msg + " Cliquer la face 1 de la liaison suivante, ou Fermer.")
        else:
            self.joint_close()
            self.statusBar().showMessage(msg)

    # ================================================================ éléments
    def new_element(self, kind):
        if not self.mech.bodies:
            return
        self.joint_close()
        self.move_close()
        base = {"point": "Point", "force": "Effort", "spring": "Ressort"}[kind]
        items = {"point": self.mech.points, "force": self.mech.forces, "spring": self.mech.springs}[kind]
        self.epanel.reset(kind, self.mech.unique_name(base, items))
        self.viewer.pick_mode = "auto"
        self.viewer.clear_selection()
        self.edock.show()
        self.edock.raise_()
        self.statusBar().showMessage("Cliquer le point dans la vue 3D (face, arête…).")

    def edit_element(self, kind, k):
        self.new_element(kind)
        P = self.epanel
        P.editing = (kind, k)
        P.kind.setEnabled(False)
        P.title.setText("<b>Modifier l'élément</b>")
        P.ok.setText("Appliquer")
        B = self.mech.bodies
        if kind == "point":
            e = self.mech.points[k]
            P.lbl[1].setText(f"{B[e.body].name} (point conservé)")
        elif kind == "force":
            e = self.mech.forces[k]
            P.lbl[1].setText(f"{B[e.body].name} (point conservé)")
            for w, v in zip(P.F, e.F):
                w.setValue(v)
            for w, v in zip(P.M, e.M):
                w.setValue(v)
            P.local.setChecked(e.local)
            P.fexpr.setText(e.expr)
        else:
            e = self.mech.springs[k]
            P.lbl[1].setText(f"{B[e.bi].name} (point conservé)")
            P.lbl[2].setText(f"{B[e.bj].name} (point conservé)")
            P.k.setValue(e.k / 1e3)
            P.L0.setValue(e.L0 * 1e3)
            P.c.setValue(e.c)
        P.name.setText(e.name)
        P.set_slot(0)

    def element_close(self):
        if self.edock.isVisible():
            self.edock.hide()
            self.viewer.clear_selection()
        self.epanel.slot = 0

    def _sel_point(self, sel):
        return get_point(self.mech, sel) if self.epanel.center.isChecked() else np.asarray(sel.point)

    def element_use_length(self):
        P = self.epanel
        pts = []
        for slot in (1, 2):
            if P.sel[slot] is not None:
                pts.append(self._sel_point(P.sel[slot]))
            elif P.editing and P.editing[0] == "spring":
                e = self.mech.springs[P.editing[1]]
                pts.append(self.mech.bodies[e.bi].to_world(e.si) if slot == 1 else self.mech.bodies[e.bj].to_world(e.sj))
        if len(pts) == 2:
            P.L0.setValue(np.linalg.norm(pts[1] - pts[0]) * 1e3)

    def element_accept(self):
        P = self.epanel
        kind = P.ekind()
        name = P.name.text().strip() or kind
        B = self.mech.bodies
        edit = P.editing[1] if P.editing else None
        try:
            s1, s2 = P.sel[1], P.sel[2]
            if kind in ("point", "force"):
                lst = self.mech.points if kind == "point" else self.mech.forces
                if edit is None and s1 is None:
                    raise ValueError("Cliquer le point d'application dans la vue 3D.")
                if s1 is not None:
                    body, X = s1.body, self._sel_point(s1)
                    loc = B[body].to_local(X)
                else:
                    body, loc = lst[edit].body, lst[edit].s
                if kind == "point":
                    e = TrackedPoint(name, body, loc)
                else:
                    e = ExtForce(name, body, loc, np.array([w.value() for w in P.F]),
                                 np.array([w.value() for w in P.M]), P.local.isChecked(), P.fexpr.text() or "1")
                    e.factor(0.0)
            else:
                lst = self.mech.springs
                if edit is None and (s1 is None or s2 is None):
                    raise ValueError("Cliquer les deux points d'attache.")
                old = lst[edit] if edit is not None else None
                bi, si = (s1.body, B[s1.body].to_local(self._sel_point(s1))) if s1 else (old.bi, old.si)
                bj, sj = (s2.body, B[s2.body].to_local(self._sel_point(s2))) if s2 else (old.bj, old.sj)
                if bi == bj:
                    raise ValueError("Les deux points doivent appartenir à deux pièces différentes.")
                e = Spring(name, bi, si, bj, sj, P.k.value() * 1e3, P.L0.value() * 1e-3, P.c.value())
            if edit is None:
                lst.append(e)
            else:
                lst[edit] = e
        except Exception as ex:
            P.status.setText(str(ex))
            return
        self.element_close()
        self.invalidate_traj()
        self.viewer.update_joints()
        self.changed(geometry=False)
        self.refresh_tree()
        self.statusBar().showMessage(f"« {name} » enregistré.", 5000)

    def delete_element(self, kind, k):
        lst = {"point": self.mech.points, "force": self.mech.forces, "spring": self.mech.springs}[kind]
        del lst[k]
        self.invalidate_traj()
        self.viewer.update_joints()
        self.changed(geometry=False)
        self.refresh_tree()

    def new_coupling(self):
        cand = [j for j in self.mech.joints if j.jtype in CouplingDialog.ROT + CouplingDialog.TR]
        if len(cand) < 1:
            QMessageBox.information(self, APP, "Créer d'abord les liaisons à coupler (pivot, glissière, "
                                               "pivot glissant ou hélicoïdale).")
            return
        dlg = CouplingDialog(self.mech, self.mech.unique_name("Engrenage", self.mech.couplings), None, self)
        if dlg.exec():
            self.mech.couplings.append(dlg.coupling())
            self._coupling_changed()

    def edit_coupling(self, k):
        dlg = CouplingDialog(self.mech, self.mech.couplings[k].name, self.mech.couplings[k], self)
        if dlg.exec():
            self.mech.couplings[k] = dlg.coupling()
            self._coupling_changed()

    def delete_coupling(self, k):
        del self.mech.couplings[k]
        self._coupling_changed()

    def _coupling_changed(self):
        self.invalidate_traj()
        self.changed()
        self.refresh_tree()
        s = self._solver()
        if s:
            a = s.analyse()
            self.statusBar().showMessage(f"Couplages mis à jour : mobilité m = {a['m']}, h = {a['h']}.", 8000)

    def edit_frame(self):
        if not self.mech.bodies:
            return
        dlg = FrameDialog(self)
        if dlg.exec():
            self.invalidate_traj()
            self.state0 = None
            self.mech.reorient(dlg.matrix())
            self.viewer.set_mechanism(self.mech)
            self.changed()
            self.refresh_tree()
            g = self.mech.gravity
            self.statusBar().showMessage("Repère général modifié. Pesanteur : g = (" +
                                         ", ".join(f"{v:g}" for v in g) + ") m/s² (Chargements ▸ Pesanteur).", 10000)

    def edit_gravity(self):
        dlg = GravityDialog(self.mech.gravity_on, self.mech.gravity, self)
        if dlg.exec():
            self.mech.gravity_on, self.mech.gravity = dlg.values()
            self.invalidate_traj()
            self.changed(geometry=False)
            self.refresh_tree()

    # ================================================================ déplacement
    def move_open(self, k=None):
        if not self.mech.bodies:
            return
        self.joint_close()
        self.element_close()
        if not isinstance(k, int):
            k = self.viewer.move_body if self.viewer.move_body is not None else \
                next((i for i, b in enumerate(self.mech.bodies) if not b.fixed), 0)
        k = min(k, len(self.mech.bodies) - 1)
        self.mpanel.set_bodies([b.name for b in self.mech.bodies], k)
        self.viewer.move_body = k
        self.viewer.move_mode = self.mpanel.mouse.isChecked()
        self.viewer.refresh_colors()
        self.mdock.show()
        self.mdock.raise_()
        self.statusBar().showMessage("Cliquer-glisser une pièce pour la déplacer (Maj : rotation, Ctrl : rotation "
                                     "autour de l'axe de visée).")

    def move_close(self):
        if self.mdock.isVisible():
            self.mdock.hide()
        if self.viewer.move_mode:
            self.viewer.move_mode = False
            self.viewer.refresh_colors()

    def move_select(self, k):
        self.viewer.move_body = k
        self.viewer.refresh_colors()

    def move_select_from_view(self, k):
        self.mpanel.set_current(k)

    def _after_move(self, k):
        b = self.mech.bodies[k]
        b.R0, b.r0 = b.R.copy(), b.r.copy()     # nouvelle position de référence
        self.state0 = None
        self.invalidate_traj()
        self.viewer.update_poses()
        self.changed(geometry=False)

    def move_done(self, k):
        self._after_move(k)
        b = self.mech.bodies[k]
        self.statusBar().showMessage(f"{b.name} : CdG en ({', '.join(f'{v * 1e3:.2f}' for v in b.r)}) mm", 6000)

    def move_step(self, kind, axis, val):
        k = self.viewer.move_body
        if k is None:
            return
        b = self.mech.bodies[k]
        if kind == "t":
            d = np.zeros(3)
            d[axis] = val
            b.r = b.r + d
        else:
            w = np.zeros(3)
            w[axis] = val
            b.R = rotvec_to_matrix(w) @ b.R
        self._after_move(k)

    def move_reset_import(self):
        k = self.viewer.move_body
        if k is None:
            return
        b = self.mech.bodies[k]
        if b.Rimp is not None:
            b.R, b.r = b.Rimp.copy(), b.rimp.copy()
        self._after_move(k)

    # ================================================================ calculs
    def _solver(self):
        if not self.mech.bodies:
            return None
        if not any(b.fixed for b in self.mech.bodies):
            QMessageBox.warning(self, APP, "Aucune pièce fixe : déclarer le bâti (clic droit sur une pièce).")
            return None
        return Solver(self.mech)

    def assemble(self):
        s = self._solver()
        if not s:
            return
        self.invalidate_traj()
        ok, err = s.solve_positions(0.0, drivers=False, maxit=200)
        self.viewer.update_poses()
        if ok:
            self.statusBar().showMessage("Assemblage réussi : toutes les liaisons sont satisfaites.", 6000)
        else:
            QMessageBox.warning(self, APP, f"Assemblage impossible : écart résiduel {err * 1e3:.4f} mm (ou rad).\n"
                                           "Vérifier les entités choisies (géométrie incompatible ?).")

    def analyse(self):
        s = self._solver()
        if not s:
            return
        a = s.analyse(drivers=False)
        nm = sum(1 for j in self.mech.joints if j.motor and not j.motor.is_effort)
        a2 = s.analyse(drivers=True)
        p = len(self.mech.bodies) - max(sum(b.fixed for b in self.mech.bodies) - 1, 0)
        rows = "".join(
            f"<tr><td>{j.name}</td><td>{j.type_label}</td><td align=center>{n_ddl(j.jtype)}</td>"
            f"<td align=center>{6 - n_ddl(j.jtype)}</td></tr>" for j in self.mech.joints)
        h = a["h"]
        verdict = ("<span style='color:#1a7f37'><b>isostatique</b></span>" if h == 0 else
                   f"<span style='color:#b05000'><b>hyperstatique d'ordre {h}</b></span>")
        res = a["residu"]
        html = f"""
<h3>Analyse du mécanisme</h3>
<table border=1 cellspacing=0 cellpadding=3>
<tr><th>Liaison</th><th>Type</th><th>n<sub>c</sub> (ddl)</th><th>n<sub>s</sub> (inconnues)</th></tr>{rows}</table>
<p>Pièces : p = {p} (dont le bâti) · liaisons : L = {len(self.mech.joints)} ·
nombre cyclomatique γ = L − p + 1 = <b>{a['gamma']}</b></p>
<h4>Approche cinématique</h4>
<p>I<sub>c</sub> = Σ n<sub>c</sub> = {a['Ic']} · E<sub>c</sub> = 6γ = {a['Ec']} ·
r<sub>c</sub> = I<sub>c</sub> − m = {a['Ic'] - a['m']}</p>
<h4>Approche statique</h4>
<p>I<sub>s</sub> = Σ n<sub>s</sub> = {a['Ns']} · E<sub>s</sub> = 6(p − 1) = {a['n']} ·
r<sub>s</sub> = rang = {a['rank']}</p>
<h4>Résultats (rang calculé sur la géométrie réelle)</h4>
<p>Mobilité <b>m = {a['m']}</b> · hyperstatisme <b>h = I<sub>s</sub> − r<sub>s</sub> = {h}</b>
(vérif. h = m − I<sub>c</sub> + E<sub>c</sub> = {a['m'] - a['Ic'] + a['Ec']}) → mécanisme {verdict}</p>
<p>Moteurs définis : {nm} · mobilités restantes une fois les moteurs imposés :
<b>{a2['m']}</b>{' (mobilités internes ou non pilotées)' if a2['m'] else ' (mouvement entièrement déterminé)'}</p>
<p style='color:#666'>Écart de fermeture actuel : {res:.2e}{' — lancer « Assembler »' if res > 1e-6 else ''}</p>
"""
        if a["Ic"] - a["m"] != a["Ec"] - 0 and a["gamma"] >= 0:
            html += ("<p style='color:#666'>Remarque : E<sub>c</sub> − r<sub>c</sub> = "
                     f"{a['Ec'] - (a['Ic'] - a['m'])} équations cinématiques dépendantes (= h).</p>")
        self.out.setHtml(html)
        self.res_dock.show()
        self.res_dock.raise_()

    def set_start(self, quiet=False):
        """La position actuellement affichée devient la position de départ du mécanisme."""
        if not self.mech.bodies:
            return
        self.sim.play.setChecked(False)
        for b in self.mech.bodies:
            b.R0, b.r0 = b.R.copy(), b.r.copy()
        self.state0 = None
        self.invalidate_traj()
        self.viewer.update_poses()
        self.changed(geometry=False)
        absm = [j for j in self.mech.joints if j.motor and not j.motor.is_effort and not j.motor.relative]
        if absm:
            r = QMessageBox.question(
                self, APP, "Ces moteurs ont une loi comptée depuis la position de définition de la liaison :\n  "
                + "\n  ".join(j.name for j in absm) + "\n\nAu calcul, ils ramèneraient le mécanisme à la valeur "
                "initiale de leur loi. Les passer en « loi relative à la position de départ » ?")
            if r == QMessageBox.Yes:
                for j in absm:
                    j.motor.relative = True
        if not quiet:
            self.statusBar().showMessage("Position de départ enregistrée : les prochains calculs partiront d'ici "
                                         "(Enregistrer pour la conserver dans le projet).", 10000)

    def position_joint(self):
        s0 = self._solver()
        if not s0:
            return
        if not any(j.jtype in JointPositionDialog.ROT + JointPositionDialog.TR for j in self.mech.joints):
            QMessageBox.information(self, APP, "Aucune liaison pivot, glissière, pivot glissant, hélicoïdale, "
                                               "appui plan ou rotule à doigt à positionner.")
            return
        dlg = JointPositionDialog(self.mech, lambda k, dof: Solver(self.mech).joint_q(k, dof)[0], self)
        if not dlg.exec():
            return
        k, dof, target = dlg.target()
        self.invalidate_traj()
        s = Solver(self.mech)
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            ok, reached = s.position_joint(k, dof, target)
        finally:
            QApplication.restoreOverrideCursor()
        self.viewer.update_poses()
        u = (lambda v: f"{np.degrees(v):.2f} °") if dof == "rotation" else (lambda v: f"{v * 1e3:.2f} mm")
        self.set_start(quiet=True)
        if ok:
            self.statusBar().showMessage(f"{self.mech.joints[k].name} placée à {u(target)} : nouvelle position "
                                         "de départ.", 10000)
        else:
            QMessageBox.warning(self, APP, f"Position {u(target)} inaccessible : le mécanisme s'arrête à "
                                           f"{u(reached)} (fin de course, point mort ou blocage). Cette position "
                                           "devient la position de départ.")

    def reset_positions(self):
        self.invalidate_traj()
        if self.state0 is not None:
            for b, (R, r) in zip(self.mech.bodies, self.state0):
                b.R, b.r = R.copy(), r.copy()
            self.state0 = None
        else:
            self.mech.reset_positions()
        self.viewer.update_poses()

    def compute(self):
        s = self._solver()
        if not s:
            return
        kind, inertia = self.sim.kind.currentData()
        if kind == "cinematique" and not any(j.motor and not j.motor.is_effort for j in self.mech.joints):
            QMessageBox.information(self, APP, "Aucun moteur en mouvement imposé : modifier une liaison (pivot, "
                                               "glissière…) et cocher « Motoriser cette liaison », ou choisir "
                                               "le calcul « Dynamique directe ».")
            return
        self.sim.play.setChecked(False)
        if self.state0 is None:
            self.state0 = [(b.R.copy(), b.r.copy()) for b in self.mech.bodies]
        else:
            for b, (R, r) in zip(self.mech.bodies, self.state0):
                b.R, b.r = R.copy(), r.copy()
        self.mech.sim.update(duree=self.sim.T.value(), pas=self.sim.N.value(), type=kind, inertie=inertia)
        s = Solver(self.mech)
        a = s.analyse(drivers=True)
        T, N = self.sim.T.value(), self.sim.N.value()
        dlg = QProgressDialog("Calcul du mouvement…", "Arrêter", 0, N + 1, self)
        dlg.setWindowModality(Qt.WindowModal)
        dlg.setMinimumDuration(300)

        def prog(i, n):
            dlg.setValue(i)
            QApplication.processEvents()
            return not dlg.wasCanceled()
        t0 = time.time()
        try:
            if kind == "dynamique":
                tr = Dynamics(s).simulate_forward(T, N, self.sim.dt.value() * 1e-3, prog)
            else:
                tr = s.simulate(T, N, prog)
            if len(tr.t):
                dlg.setLabelText("Calcul des vitesses, accélérations et efforts…")
                dlg.setValue(0)
                st = [(b.R.copy(), b.r.copy()) for b in self.mech.bodies]
                res = compute_results(self.mech, tr, inertia, prog)
                for b, (R, r) in zip(self.mech.bodies, st):
                    b.R, b.r = R, r
            else:
                res = None
        except Exception as e:
            dlg.close()
            QMessageBox.critical(self, APP, f"Erreur de calcul :\n{e}\n\n{traceback.format_exc()}")
            return
        dlg.close()
        self.traj = tr
        if len(tr.t) == 0:
            QMessageBox.warning(self, APP, tr.message or "Échec du calcul.")
            return
        self.results = res
        self.viewer.set_trajectories(res.traj_points, res.vel_points)
        defaults = [k for k in res.series if k.startswith("m") and (k.endswith("eff") or k.endswith("pos"))]
        if kind == "dynamique" and not defaults:
            defaults = ["Ec", "Ep", "Em"]
        defaults += [k for k in res.series if k.startswith("p") and k.endswith("Vn")]
        self.curves.set_results(res, defaults)
        if not self.cdock.isVisible():
            self.cdock.show()
            self.resizeDocks([self.cdock], [int(self.height() * 0.34)], Qt.Vertical)
        self.sim.slider.setEnabled(True)
        self.sim.slider.setRange(0, len(tr.t) - 1)
        self.sim.slider.setValue(0)
        self.show_frame(0)
        info = f"{len(tr.t)} positions calculées en {time.time() - t0:.1f} s."
        if kind == "cinematique" and a["m"] > 0:
            info += f" Attention : {a['m']} mobilité(s) non pilotée(s), le solveur choisit la solution la plus proche."
        if not tr.ok:
            QMessageBox.warning(self, APP, tr.message + f"\n\nRésultats disponibles jusqu'à t = {tr.t[-1]:.4f} s.")
        self.statusBar().showMessage(info, 10000)
        self.sim.play.setChecked(True)

    def goto_time(self, t):
        if self.traj is None:
            return
        self.sim.play.setChecked(False)
        self.sim.slider.setValue(int(np.argmin(np.abs(self.traj.t - t))))

    def frame_report(self, i):
        res = self.results
        if res is None or not self.res_dock.isVisible():
            return
        B = self.mech.bodies
        h = [f"<h3>Résultats à t = {res.t[i]:.4f} s</h3><p style='color:#666'>{res.mode}</p>"]
        for w in res.warnings:
            h.append(f"<p style='color:#b05000'>⚠ {w}</p>")
        mot = [j for j in self.mech.joints if j.motor]
        if mot:
            h.append("<h4>Moteurs</h4><table border=1 cellspacing=0 cellpadding=3><tr><th>Moteur</th>"
                     "<th>Position</th><th>Effort</th><th>Puissance</th></tr>")
            S = res.series

            def z(key):
                d = S[key].data
                v = d[i]
                return 0.0 if abs(v) < 1e-7 * max(np.nanmax(np.abs(d)), 1e-30) else v
            for j in mot:
                rot = j.motor.dof == "rotation"
                h.append(f"<tr><td>{j.name}</td><td align=right>{S[f'm{j.name}pos'].data[i]:.2f} "
                         f"{'°' if rot else 'mm'}</td><td align=right>{z(f'm{j.name}eff'):.4g} "
                         f"{'N·m' if rot else 'N'}</td><td align=right>{z(f'm{j.name}P'):.4g} W</td></tr>")
                if f"m{j.name}Cm" in S:
                    h.append(f"<tr><td><i>côté moteur</i></td><td align=right>{S[f'm{j.name}wm'].data[i]:.1f} "
                             f"tr/min</td><td align=right>{z(f'm{j.name}Cm'):.4g} N·m</td>"
                             f"<td align=right>{z(f'm{j.name}Pm'):.4g} W</td></tr>")
            h.append("</table>")
        fr = [j for j in self.mech.joints if f"f{j.name}P" in res.series]
        if fr:
            S = res.series
            h.append("<h4>Frottements</h4><table border=1 cellspacing=0 cellpadding=3><tr><th>Liaison</th>"
                     "<th>Couple / effort</th><th>Puissance dissipée</th></tr>")
            for j in fr:
                v = (f"{S[f'f{j.name}C'].data[i]:.4g} N·m" if f"f{j.name}C" in S else "") + \
                    (f" {S[f'f{j.name}F'].data[i]:.4g} N" if f"f{j.name}F" in S else "")
                h.append(f"<tr><td>{j.name}</td><td align=right>{v}</td>"
                         f"<td align=right>{S[f'f{j.name}P'].data[i]:.4g} W</td></tr>")
            h.append("</table>")
        h.append("<h4>Actions mécaniques transmissibles par les liaisons</h4>"
                 "<p style='color:#666;font-size:11px'>Torseur de l'action de la pièce 1 sur la pièce 2, au centre "
                 "de la liaison, dans le repère de la liaison (z = axe). Forces en N, moments en N·m.</p>"
                 "<table border=1 cellspacing=0 cellpadding=3><tr><th>Liaison</th><th>X</th><th>Y</th><th>Z</th>"
                 "<th>L</th><th>M</th><th>N</th></tr>")
        for j in self.mech.joints:
            T = res.torsors[j.name][i]
            sc = max(np.max(np.abs(T)), 1e-30)
            cells = "".join(f"<td align=right>{(0.0 if abs(v) < 1e-9 * sc else v):.4g}</td>" for v in T)
            h.append(f"<tr><td>{j.name}<br><small>{B[j.bi].name}→{B[j.bj].name}</small></td>{cells}</tr>")
        h.append("</table>")
        S = res.series
        h.append(f"<h4>Énergies</h4><p>Ec = {S['Ec'].data[i]:.5g} J · Ep = {S['Ep'].data[i]:.5g} J · "
                 f"E ressorts = {S['Er'].data[i]:.5g} J · total = {S['Em'].data[i]:.5g} J</p>")
        sb = self.out.verticalScrollBar().value()
        self.out.setHtml("".join(h))
        self.out.verticalScrollBar().setValue(sb)

    # ================================================================ animation
    def show_frame(self, i):
        tr = self.traj
        if tr is None or i >= len(tr.t):
            return
        for k, b in enumerate(self.mech.bodies):
            b.R, b.r = tr.R[i, k], tr.r[i, k]
        self.viewer.frame = i
        self.viewer.update_poses()
        self.curves.set_time(tr.t[i])
        self.frame_report(i)
        mv = " · ".join(f"{n} = {np.degrees(v[i]) if self._is_rot(n) else v[i] * 1e3:.2f}"
                        f"{'°' if self._is_rot(n) else ' mm'}" for n, v in tr.motor_values.items())
        self.sim.tlabel.setText(f"t = {tr.t[i]:.3f} s")
        self.statusBar().showMessage(mv)

    def _is_rot(self, name):
        for j in self.mech.joints:
            if j.name == name and j.motor:
                return j.motor.dof == "rotation"
        return True

    def play(self, on):
        if on and self.traj is not None:
            i = self.sim.slider.value()
            if i >= len(self.traj.t) - 1:
                i = 0
            self.play_t0 = time.time() - (self.traj.t[i] - self.traj.t[0]) / self.sim.speed.currentData()
            self.timer.start()
        else:
            self.timer.stop()
            if on:
                self.sim.play.setChecked(False)

    def tick(self):
        tr = self.traj
        if tr is None:
            self.timer.stop()
            return
        span = tr.t[-1] - tr.t[0]
        el = (time.time() - self.play_t0) * self.sim.speed.currentData()
        if el > span:
            if self.sim.loop.isChecked() and span > 0:
                el = el % span
                self.play_t0 = time.time() - el / self.sim.speed.currentData()
            else:
                self.sim.slider.setValue(len(tr.t) - 1)
                self.sim.play.setChecked(False)
                return
        i = int(np.searchsorted(tr.t, tr.t[0] + el))
        self.sim.slider.setValue(min(i, len(tr.t) - 1))


WELCOME = """
<h2>MecaSim – assemblage, cinématique, statique et dynamique</h2>
<h4>1. Modèle</h4>
<ul>
<li><b>Fichier ▸ Importer STEP</b> : la première pièce est le <b>bâti</b> (clic droit dans l'arbre pour changer).
Double-clic sur une pièce : masse volumique, masse, inertie.</li>
<li><b>Pièces ▸ Déplacer</b> (Ctrl+D) : glisser = translation, Maj = rotation, Ctrl = rotation autour de l'axe de visée.</li>
<li><b>Liaisons ▸ Nouvelle liaison</b> (Ctrl+L) : choisir le type, cliquer une face ou une arête sur chaque pièce
(entité 1 en rouge, entité 2 en bleu). Une arête circulaire donne un axe et un centre.</li>
<li><b>Motoriser</b> une liaison : <i>mouvement imposé</i> (vitesse, sinusoïde, f(t)) ou <i>effort imposé</i>
(couple ou force).</li>
<li><b>Motoréducteur</b> (rapport, rendement, inertie du rotor), <b>frottement</b> (sec, μ·N, visqueux) : dans le panneau
de la liaison. <b>Liaisons ▸ Engrenage / couplage</b> (Ctrl+G) : engrenages, pignon-crémaillère, vis-écrou.</li>
<li><b>Pièces ▸ Repère général</b> : changer l'ordre et le sens des axes (modèle avec Y vertical…).</li>
<li><b>Calcul ▸ Positionner une liaison</b> (Ctrl+K) ou bouton <b>Définir comme départ</b> de la barre d'animation :
choisir la position de départ du mécanisme. Les moteurs en <i>loi relative</i> partent de cette position.</li>
</ul>
<h4>2. Chargements et points suivis</h4>
<ul>
<li><b>Chargements ▸ Pesanteur</b>, <b>Effort extérieur</b> (force + moment en un point, éventuellement × f(t)),
<b>Ressort – amortisseur</b> entre deux points.</li>
<li><b>Résultats ▸ Ajouter un point suivi</b> (Ctrl+P) : trajectoire, vitesse et accélération du point.</li>
</ul>
<h4>3. Calcul</h4>
<ul>
<li><b>Mobilité</b> (F6) : m, h, I<sub>c</sub>, E<sub>c</sub>, I<sub>s</sub>, E<sub>s</sub>.</li>
<li><b>Cinématique + efforts quasi-statiques</b> : mouvement imposé par les moteurs, efforts sans inertie.</li>
<li><b>Cinématique + dynamique inverse</b> : idem avec les effets d'inertie (couple moteur nécessaire).</li>
<li><b>Dynamique directe</b> : le mouvement résulte des efforts (pesanteur, ressorts, moteurs en effort…).</li>
</ul>
<h4>4. Résultats</h4>
<p><b>Courbes</b> (F7) : cocher les grandeurs ; l'abscisse peut être une autre grandeur (loi entrée-sortie) ;
survol = valeurs x et y du point de la courbe ; clic = épingler ces valeurs et aller à cet instant ; export CSV (séparateur « ; », virgule décimale).
Le panneau <b>Résultats</b> donne, à l'instant affiché, les efforts moteurs et les torseurs des liaisons.</p>
<p><b>Vue 3D</b> : clic gauche glissé = rotation · molette = zoom · Maj+glisser = translation · T = transparence.</p>
<p>Exemples : <code>exemples/bielle_manivelle.mecasim</code> (cinématique, dynamique inverse) et
<code>exemples/bielle_manivelle_dynamique.mecasim</code> (dynamique directe).</p>
"""
