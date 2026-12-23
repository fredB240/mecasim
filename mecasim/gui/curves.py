"""Panneau des courbes (matplotlib) et export CSV / image."""
from __future__ import annotations

import numpy as np
from .. import qtcompat  # noqa: F401  (choix PySide6 / PyQt5)
import matplotlib
matplotlib.use("QtAgg")
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg, NavigationToolbar2QT
from matplotlib.figure import Figure
from qtpy.QtCore import Qt, Signal
from qtpy.QtWidgets import (QWidget, QHBoxLayout, QVBoxLayout, QTreeWidget, QTreeWidgetItem, QComboBox,
                               QLabel, QPushButton, QSplitter, QFileDialog, QCheckBox, QMessageBox)

matplotlib.rcParams.update({"font.size": 8, "axes.titlesize": 8, "legend.fontsize": 7,
                            "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.labelsize": 8})

def robust_limits(arrays, rel=1e-6):
    """Limites d'axe : une grandeur quasi constante (bruit numérique ~1e-12) ne doit pas être zoomée."""
    vals = np.concatenate([np.asarray(a, float).ravel() for a in arrays]) if arrays else np.zeros(0)
    vals = vals[np.isfinite(vals)]
    if not len(vals):
        return None
    lo, hi = float(vals.min()), float(vals.max())
    mag = max(abs(lo), abs(hi))
    if hi - lo > rel * mag and hi - lo > 1e-12:
        return None                              # variation réelle : échelle automatique
    c = 0.5 * (lo + hi)
    pad = 0.1 * mag if mag > 1e-12 else 1.0
    return c - pad, c + pad


COLORS = ["#2a6fdb", "#e5533d", "#2a9d5c", "#9b51e0", "#e0a100", "#16a3b8", "#d63384", "#5c6670"]


class CurvesPanel(QWidget):
    time_clicked = Signal(float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.res = None
        self.cursor_t = None
        lay = QHBoxLayout(self)
        sp = QSplitter(Qt.Horizontal)
        lay.addWidget(sp)
        left = QWidget()
        lv = QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        lv.addWidget(QLabel("Grandeurs (cocher pour tracer)"))
        self.tree = QTreeWidget()
        self.tree.setHeaderHidden(True)
        self.tree.itemChanged.connect(self._changed)
        lv.addWidget(self.tree, 1)
        h = QHBoxLayout()
        h.addWidget(QLabel("Abscisse"))
        self.xaxis = QComboBox()
        self.xaxis.currentIndexChanged.connect(self.redraw)
        h.addWidget(self.xaxis, 1)
        lv.addLayout(h)
        self.sep = QCheckBox("Un graphe par unité")
        self.sep.setChecked(True)
        self.sep.toggled.connect(self.redraw)
        lv.addWidget(self.sep)
        self.readv = QCheckBox("Lecture des valeurs au survol (clic : épingler)")
        self.readv.setChecked(True)
        lv.addWidget(self.readv)
        bpin = QPushButton("Effacer les valeurs épinglées")
        bpin.clicked.connect(self.clear_pins)
        lv.addWidget(bpin)
        h = QHBoxLayout()
        b = QPushButton("Tout décocher")
        b.clicked.connect(self.clear_checks)
        h.addWidget(b)
        b = QPushButton("Exporter CSV…")
        b.clicked.connect(self.export_csv)
        h.addWidget(b)
        lv.addLayout(h)
        sp.addWidget(left)
        right = QWidget()
        rv = QVBoxLayout(right)
        rv.setContentsMargins(0, 0, 0, 0)
        self.fig = Figure(figsize=(6, 3), dpi=96, layout="constrained")
        self.canvas = FigureCanvasQTAgg(self.fig)
        self.canvas.mpl_connect("button_press_event", self._click)
        self.canvas.mpl_connect("motion_notify_event", self._hover)
        self.canvas.mpl_connect("axes_leave_event", lambda e: self._hide_hover())
        self.hover = {}          # axes -> (marqueur, annotation)
        self.cur = None          # point survolé : (axes, x, y, ligne)
        self.pins = []
        rv.addWidget(NavigationToolbar2QT(self.canvas, self))
        rv.addWidget(self.canvas, 1)
        self.info = QLabel()
        self.info.setStyleSheet("color:#555")
        rv.addWidget(self.info)
        sp.addWidget(right)
        sp.setSizes([300, 900])
        self.cursors = []

    # ------------------------------------------------------------
    def set_results(self, res, default_keys=()):
        checked = set(self.checked_keys()) if self.res is not None else set()
        self.res = res
        self.tree.blockSignals(True)
        self.tree.clear()
        groups = {}
        for g, lst in res.groups().items():
            parts = g.split(" / ")
            parent = None
            path = ""
            for p in parts:
                path = f"{path}/{p}"
                if path not in groups:
                    it = QTreeWidgetItem([p]) if parent is None else QTreeWidgetItem(parent, [p])
                    if parent is None:
                        self.tree.addTopLevelItem(it)
                    groups[path] = it
                parent = groups[path]
            for s in lst:
                it = QTreeWidgetItem(parent, [f"{s.label} ({s.unit})"])
                it.setData(0, Qt.UserRole, s.key)
                it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
                on = s.key in checked or (not checked and s.key in default_keys)
                it.setCheckState(0, Qt.Checked if on else Qt.Unchecked)
        self.tree.collapseAll()
        for i in range(self.tree.topLevelItemCount()):
            self.tree.topLevelItem(i).setExpanded(True)
        self.tree.blockSignals(False)
        cur = self.xaxis.currentData()
        self.xaxis.blockSignals(True)
        self.xaxis.clear()
        self.xaxis.addItem("Temps t (s)", None)
        for s in res.series.values():
            self.xaxis.addItem(s.title, s.key)
        i = self.xaxis.findData(cur)
        self.xaxis.setCurrentIndex(max(i, 0))
        self.xaxis.blockSignals(False)
        self.info.setText(res.mode + ("  ·  ⚠ " + " ⚠ ".join(res.warnings) if res.warnings else ""))
        self.info.setWordWrap(True)
        self.redraw()

    def clear(self):
        self.res = None
        self.tree.clear()
        self.fig.clear()
        self.canvas.draw_idle()
        self.info.clear()

    def checked_keys(self):
        out = []

        def walk(it):
            k = it.data(0, Qt.UserRole)
            if k and it.checkState(0) == Qt.Checked:
                out.append(k)
            for i in range(it.childCount()):
                walk(it.child(i))
        for i in range(self.tree.topLevelItemCount()):
            walk(self.tree.topLevelItem(i))
        return out

    def clear_checks(self):
        self.tree.blockSignals(True)

        def walk(it):
            if it.data(0, Qt.UserRole):
                it.setCheckState(0, Qt.Unchecked)
            for i in range(it.childCount()):
                walk(it.child(i))
        for i in range(self.tree.topLevelItemCount()):
            walk(self.tree.topLevelItem(i))
        self.tree.blockSignals(False)
        self.redraw()

    def _changed(self, it, col):
        if it.data(0, Qt.UserRole):
            self.redraw()

    def redraw(self):
        self.fig.clear()
        self.cursors = []
        self.hover = {}
        self.pins = []
        self.cur = None
        if self.res is None:
            self.canvas.draw_idle()
            return
        keys = self.checked_keys()
        xk = self.xaxis.currentData()
        if xk is None:
            x, xl = self.res.t, "t (s)"
        else:
            s = self.res.series[xk]
            x, xl = s.data, s.title
        if not keys:
            ax = self.fig.add_subplot(111)
            ax.text(0.5, 0.5, "Cocher des grandeurs dans la liste", ha="center", va="center",
                    transform=ax.transAxes, color="#888")
            ax.set_axis_off()
            self.canvas.draw_idle()
            return
        series = [self.res.series[k] for k in keys]
        if self.sep.isChecked():
            units = []
            for s in series:
                if s.unit not in units:
                    units.append(s.unit)
        else:
            units = [None]
        axes = []
        for n, u in enumerate(units):
            ax = self.fig.add_subplot(len(units), 1, n + 1, sharex=axes[0] if axes else None)
            axes.append(ax)
            sub = [s for s in series if u is None or s.unit == u]
            for c, s in enumerate(sub):
                lab = s.title if u is None else f"{s.group.split(' / ')[-1]} – {s.label}"
                ln, = ax.plot(x, s.data, color=COLORS[series.index(s) % len(COLORS)], lw=1.4, label=lab, gid="data")
                ln.meta = (s.group.split(" / ")[-1] + " – " + s.label, s.unit)
            ax.ticklabel_format(axis="both", useOffset=False)
            lim = robust_limits([s.data for s in sub])
            if lim:
                ax.set_ylim(*lim)
            if xk is not None:
                xl_lim = robust_limits([x])
                if xl_lim:
                    ax.set_xlim(*xl_lim)
            ax.grid(True, color="#e3e3e3", lw=0.8)
            ax.spines[["top", "right"]].set_visible(False)
            if u is not None:
                ax.set_ylabel(u)
            ax.legend(fontsize=8, frameon=False, loc="best")
            if xk is None:
                self.cursors.append(ax.axvline(self.cursor_t if self.cursor_t is not None else x[0],
                                               color="#888", lw=1, ls="--"))
        axes[-1].set_xlabel(xl)
        self.xlabel = xl
        self.canvas.draw_idle()

    def set_time(self, t):
        self.cursor_t = t
        if self.cursors and self.isVisible():
            for c in self.cursors:
                c.set_xdata([t, t])
            self.canvas.draw_idle()

    # ------------------------------------------------------------ lecture des valeurs
    @staticmethod
    def _fmt(v):
        if v == 0 or 1e-3 <= abs(v) < 1e6:
            return f"{v:.5g}".replace(".", ",")
        return f"{v:.4e}".replace(".", ",")

    def _nearest(self, ev):
        ax = ev.inaxes
        best = None
        for ln in ax.get_lines():
            if ln.get_gid() != "data":
                continue
            xy = ln.get_xydata()
            if not len(xy):
                continue
            d = ax.transData.transform(xy)
            dist = np.hypot(d[:, 0] - ev.x, d[:, 1] - ev.y)
            i = int(np.nanargmin(dist))
            if best is None or dist[i] < best[0]:
                best = (dist[i], ln, xy[i, 0], xy[i, 1])
        return best

    def _text(self, ln, x, y):
        name, unit = getattr(ln, "meta", (ln.get_label(), ""))
        xl = getattr(self, "xlabel", "x")
        return f"{name}\n{xl} : {self._fmt(x)}\nvaleur : {self._fmt(y)} {unit}"

    def _hide_hover(self):
        changed = False
        for m, a in self.hover.values():
            if m.get_visible():
                m.set_visible(False)
                a.set_visible(False)
                changed = True
        self.cur = None
        if changed:
            self.canvas.draw_idle()

    def _hover(self, ev):
        if not self.readv.isChecked() or ev.inaxes is None or self.canvas.toolbar.mode != "":
            self._hide_hover()
            return
        b = self._nearest(ev)
        if b is None or b[0] > 60:
            self._hide_hover()
            return
        _, ln, x, y = b
        ax = ev.inaxes
        if ax not in self.hover:
            m, = ax.plot([], [], "o", ms=8, mfc="white", mew=2, zorder=10, gid="mark")
            a = ax.annotate("", (0, 0), xytext=(12, 12), textcoords="offset points", fontsize=8, zorder=11,
                            bbox=dict(boxstyle="round,pad=0.4", fc="white", ec="#888", alpha=0.95))
            self.hover[ax] = (m, a)
        for other, (m2, a2) in self.hover.items():
            if other is not ax:
                m2.set_visible(False)
                a2.set_visible(False)
        m, a = self.hover[ax]
        m.set_data([x], [y])
        m.set_mec(ln.get_color())
        m.set_visible(True)
        a.xy = (x, y)
        a.set_text(self._text(ln, x, y))
        right = ev.x > ax.bbox.x0 + 0.65 * ax.bbox.width
        top = ev.y > ax.bbox.y0 + 0.6 * ax.bbox.height
        a.set_position((-12 if right else 12, -12 if top else 12))
        a.set_ha("right" if right else "left")
        a.set_va("top" if top else "bottom")
        a.set_visible(True)
        self.cur = (ax, x, y, ln)
        self.info.setText(self._text(ln, x, y).replace("\n", "  ·  "))
        self.canvas.draw_idle()

    def clear_pins(self):
        for p in self.pins:
            for o in p:
                o.remove()
        self.pins = []
        self.canvas.draw_idle()

    def _click(self, ev):
        if ev.inaxes is None or ev.button != 1 or self.canvas.toolbar.mode != "":
            return
        if self.readv.isChecked() and self.cur is not None and self.cur[0] is ev.inaxes:
            ax, x, y, ln = self.cur
            m, = ax.plot([x], [y], "o", ms=7, mfc=ln.get_color(), mec="white", zorder=9, gid="pin")
            a = ax.annotate(self._text(ln, x, y), (x, y), xytext=(10, -14), textcoords="offset points",
                            fontsize=8, va="top", zorder=9,
                            bbox=dict(boxstyle="round,pad=0.3", fc="#fffbe6", ec=ln.get_color(), alpha=0.95))
            self.pins.append((m, a))
            self.canvas.draw_idle()
        if self.xaxis.currentData() is None:
            x = self.cur[1] if (self.readv.isChecked() and self.cur is not None) else ev.xdata
            self.time_clicked.emit(float(x))

    def export_csv(self):
        if self.res is None:
            return
        keys = self.checked_keys()
        msg = QMessageBox(self)
        msg.setWindowTitle("Export CSV")
        msg.setText("Exporter quelles grandeurs ?")
        b1 = msg.addButton("Les grandeurs cochées", QMessageBox.AcceptRole)
        b2 = msg.addButton("Toutes", QMessageBox.AcceptRole)
        msg.addButton(QMessageBox.Cancel)
        if not keys:
            b1.setEnabled(False)
        msg.exec()
        if msg.clickedButton() not in (b1, b2):
            return
        sel = keys if msg.clickedButton() is b1 else None
        p, _ = QFileDialog.getSaveFileName(self, "Exporter CSV", "resultats.csv", "CSV (*.csv)")
        if p:
            self.res.export_csv(p, sel)
