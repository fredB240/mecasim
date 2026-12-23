"""Éditeur graphique de profil de commande et aperçu d'une loi de pilotage."""
from __future__ import annotations

import numpy as np
from .. import qtcompat  # noqa: F401  (choix PySide6 / PyQt5)
import matplotlib
matplotlib.use("QtAgg")
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from qtpy.QtCore import Qt
from qtpy.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QTableWidget, QTableWidgetItem, QPushButton,
                               QLabel, QDialogButtonBox, QCheckBox, QDoubleSpinBox, QHeaderView, QSplitter,
                               QWidget, QFormLayout, QMessageBox)

from .curves import robust_limits


class ProfileDialog(QDialog):
    """Dessin d'un profil linéaire par morceaux (vitesse ou effort) en fonction du temps.

    Souris : clic gauche dans le vide = ajouter un point ; glisser un point = le déplacer ;
    clic droit sur un point = le supprimer.
    """

    def __init__(self, pts, unit, effort=False, cycle=False, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Profil de commande")
        self.resize(1050, 620)
        self.unit = unit
        self.effort = effort
        self.pts = [list(map(float, p)) for p in (pts or [(0, 0), (1, 0)])]
        self.drag = None
        self.snap_t = 0.01
        lay = QVBoxLayout(self)
        what = "de l'effort" if effort else "de la vitesse"
        msg = QLabel(f"Profil {what} en fonction du temps. <b>Clic gauche</b> dans le graphe : ajouter un point · "
                     f"<b>glisser</b> un point : le déplacer · <b>clic droit</b> sur un point : le supprimer. "
                     f"Les valeurs peuvent aussi être saisies dans le tableau.")
        msg.setWordWrap(True)
        lay.addWidget(msg)
        sp = QSplitter(Qt.Horizontal)
        left = QWidget()
        lv = QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        self.table = QTableWidget(0, 2)
        self.table.setHorizontalHeaderLabels(["t (s)", f"{'effort' if effort else 'vitesse'} ({unit})"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.itemChanged.connect(self._table_changed)
        lv.addWidget(self.table, 1)
        h = QHBoxLayout()
        b = QPushButton("+ Point")
        b.clicked.connect(self._add_row)
        h.addWidget(b)
        b = QPushButton("− Point")
        b.clicked.connect(self._del_row)
        h.addWidget(b)
        lv.addLayout(h)
        f = QFormLayout()
        self.snap = QDoubleSpinBox()
        self.snap.setRange(0, 10)
        self.snap.setDecimals(3)
        self.snap.setValue(0.01)
        self.snap.setSuffix(" s")
        self.snap.setToolTip("Magnétisme sur le temps (0 = désactivé)")
        f.addRow("Pas de grille (t)", self.snap)
        self.vsnap = QDoubleSpinBox()
        self.vsnap.setRange(0, 1e6)
        self.vsnap.setDecimals(3)
        self.vsnap.setValue(0)
        self.vsnap.setToolTip("Magnétisme sur la valeur (0 = désactivé)")
        f.addRow(f"Pas de grille ({unit})", self.vsnap)
        self.cycle = QCheckBox("Répéter le profil (cycle)")
        self.cycle.setChecked(cycle)
        f.addRow(self.cycle)
        lv.addLayout(f)
        sp.addWidget(left)
        self.fig = Figure(figsize=(7, 5), dpi=96, layout="constrained")
        self.canvas = FigureCanvasQTAgg(self.fig)
        self.ax = self.fig.add_subplot(211 if not effort else 111)
        self.ax2 = None if effort else self.fig.add_subplot(212, sharex=self.ax)
        self.canvas.mpl_connect("button_press_event", self._press)
        self.canvas.mpl_connect("motion_notify_event", self._motion)
        self.canvas.mpl_connect("button_release_event", self._release)
        sp.addWidget(self.canvas)
        sp.setSizes([300, 750])
        lay.addWidget(sp, 1)
        self.info = QLabel()
        lay.addWidget(self.info)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.accepted.connect(self._ok)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)
        self._fill_table()
        self._limits = None
        self.redraw(rescale=True)

    # ------------------------------------------------------------ données
    def _sorted(self):
        self.pts.sort(key=lambda p: p[0])

    def _fill_table(self):
        self.table.blockSignals(True)
        self._sorted()
        self.table.setRowCount(len(self.pts))
        for i, (t, v) in enumerate(self.pts):
            self.table.setItem(i, 0, QTableWidgetItem(f"{t:.4g}"))
            self.table.setItem(i, 1, QTableWidgetItem(f"{v:.6g}"))
        self.table.blockSignals(False)

    def _table_changed(self, item):
        try:
            v = float(item.text().replace(",", "."))
        except ValueError:
            self._fill_table()
            return
        r, c = item.row(), item.column()
        if c == 0 and v < 0:
            v = 0.0
        self.pts[r][c] = v
        self._fill_table()
        self.redraw(rescale=True)

    def _add_row(self):
        if self.pts:
            t, v = self.pts[-1]
            dt = (self.pts[-1][0] - self.pts[-2][0]) if len(self.pts) > 1 else 0.5
            self.pts.append([t + max(dt, 0.1), v])
        else:
            self.pts.append([0.0, 0.0])
        self._fill_table()
        self.redraw(rescale=True)

    def _del_row(self):
        r = self.table.currentRow()
        if len(self.pts) > 1:
            del self.pts[r if r >= 0 else -1]
            self._fill_table()
            self.redraw(rescale=True)

    # ------------------------------------------------------------ dessin
    def redraw(self, rescale=False):
        ax = self.ax
        if not rescale and ax.lines:
            xl, yl = ax.get_xlim(), ax.get_ylim()
        else:
            xl = yl = None
        ax.clear()
        P = np.array(self.pts)
        tmax = max(P[:, 0].max(), 1e-3)
        tt = np.append(P[:, 0], tmax * 1.15)
        vv = np.append(P[:, 1], P[-1, 1])
        ax.plot(tt, vv, color="#2a6fdb", lw=1.8)
        ax.plot(P[:, 0], P[:, 1], "o", color="#e5533d", ms=7, zorder=5)
        ax.axhline(0, color="#999", lw=0.8)
        ax.grid(True, color="#e6e6e6")
        ax.set_ylabel(f"{'effort' if self.effort else 'vitesse'} ({self.unit})")
        ax.ticklabel_format(useOffset=False)
        if xl is None:
            span = np.ptp(P[:, 1])
            pad = 0.15 * (span if span > 0 else max(abs(P[:, 1]).max(), 1.0))
            ax.set_xlim(-0.03 * tmax, tmax * 1.15)
            ax.set_ylim(min(P[:, 1].min(), 0) - pad, max(P[:, 1].max(), 0) + pad)
        else:
            ax.set_xlim(xl)
            ax.set_ylim(yl)
        if self.ax2 is not None:
            from ..laws import profile
            a2 = self.ax2
            a2.clear()
            t = np.linspace(0, tmax * 1.15, 400)
            q = [profile({"pts": self.pts}, x)[0] for x in t]
            a2.plot(t, q, color="#2a9d5c", lw=1.6)
            a2.grid(True, color="#e6e6e6")
            pu = "°" if "°" in self.unit else "mm"
            a2.set_ylabel(f"position ({pu})")
            a2.set_xlabel("t (s)")
            a2.ticklabel_format(useOffset=False)
            lim = robust_limits([q])
            if lim:
                a2.set_ylim(*lim)
            disp = profile({"pts": self.pts}, tmax)[0]
            self.info.setText(f"Déplacement total sur [0 ; {tmax:g} s] : {disp:.4g} {pu}")
        else:
            ax.set_xlabel("t (s)")
        self.canvas.draw_idle()

    def _near(self, ev, tol=10):
        best = None
        for i, (t, v) in enumerate(self.pts):
            x, y = self.ax.transData.transform((t, v))
            d = np.hypot(x - ev.x, y - ev.y)
            if d < tol and (best is None or d < best[0]):
                best = (d, i)
        return None if best is None else best[1]

    def _snap(self, t, v):
        st, sv = self.snap.value(), self.vsnap.value()
        if st > 0:
            t = round(t / st) * st
        if sv > 0:
            v = round(v / sv) * sv
        return float(max(t, 0.0)), float(v)

    def _press(self, ev):
        if ev.inaxes is not self.ax or ev.xdata is None:
            return
        i = self._near(ev)
        if ev.button == 3:
            if i is not None and len(self.pts) > 1:
                del self.pts[i]
                self._fill_table()
                self.redraw()
            return
        if ev.button != 1:
            return
        if i is None:
            t, v = self._snap(ev.xdata, ev.ydata)
            self.pts.append([t, v])
            self._sorted()
            i = next(k for k, p in enumerate(self.pts) if p[0] == t and p[1] == v)
            self._fill_table()
            self.redraw()
        self.drag = i

    def _motion(self, ev):
        if self.drag is None or ev.inaxes is not self.ax or ev.xdata is None:
            return
        t, v = self._snap(ev.xdata, ev.ydata)
        i = self.drag
        lo = self.pts[i - 1][0] if i > 0 else 0.0
        hi = self.pts[i + 1][0] if i + 1 < len(self.pts) else np.inf
        self.pts[i] = [min(max(t, lo), hi), v]
        self.redraw()

    def _release(self, ev):
        if self.drag is not None:
            self.drag = None
            self._fill_table()
            self.redraw()

    def _ok(self):
        if len(self.pts) < 1:
            QMessageBox.warning(self, "Profil", "Définir au moins un point.")
            return
        self._sorted()
        self.accept()

    def result_params(self):
        return {"pts": [list(p) for p in self.pts], "cycle": self.cycle.isChecked()}


class LawPreviewDialog(QDialog):
    """Aperçu position / vitesse / accélération (ou effort) d'une loi de moteur."""

    def __init__(self, motor, T, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Aperçu de la loi de pilotage")
        self.resize(760, 620)
        lay = QVBoxLayout(self)
        fig = Figure(figsize=(7, 6), dpi=96, layout="constrained")
        can = FigureCanvasQTAgg(fig)
        lay.addWidget(can, 1)
        t = np.linspace(0, T, 801)
        rot = motor.dof == "rotation"
        try:
            q = np.array([motor.value(x) for x in t])
            d = np.array([motor.derivatives(x) for x in t])
        except Exception as e:
            lay.addWidget(QLabel(f"Erreur dans la loi : {e}"))
            return
        if motor.is_effort:
            u = "N·m" if rot else "N"
            rows = [(q, f"{'couple' if rot else 'force'} ({u})", "#d62828")]
        else:
            if rot:
                rows = [(np.degrees(q), "position (°)", "#2a9d5c"),
                        (np.degrees(d[:, 0]), "vitesse (°/s)", "#2a6fdb"),
                        (np.degrees(d[:, 1]), "accélération (°/s²)", "#e5533d")]
            else:
                rows = [(q * 1e3, "position (mm)", "#2a9d5c"), (d[:, 0] * 1e3, "vitesse (mm/s)", "#2a6fdb"),
                        (d[:, 1] * 1e3, "accélération (mm/s²)", "#e5533d")]
        axes = []
        for k, (y, lab, col) in enumerate(rows):
            ax = fig.add_subplot(len(rows), 1, k + 1, sharex=axes[0] if axes else None)
            ax.plot(t, y, color=col, lw=1.6)
            ax.set_ylabel(lab)
            ax.grid(True, color="#e6e6e6")
            ax.ticklabel_format(useOffset=False)
            lim = robust_limits([y])
            if lim:
                ax.set_ylim(*lim)
            axes.append(ax)
        axes[-1].set_xlabel("t (s)")
        bb = QDialogButtonBox(QDialogButtonBox.Close)
        bb.rejected.connect(self.reject)
        lay.addWidget(bb)
