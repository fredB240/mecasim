"""Panneaux de l'interface : édition de liaison, propriétés de pièce, simulation."""
from __future__ import annotations

from .. import qtcompat  # noqa: F401  (choix PySide6 / PyQt5)
from ..qtcompat import set_row_visible
from qtpy.QtCore import Qt, Signal
from qtpy.QtGui import QColor
from qtpy.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QFormLayout, QComboBox, QLabel,
                               QPushButton, QCheckBox, QDoubleSpinBox, QLineEdit, QGroupBox, QDialog,
                               QDialogButtonBox, QColorDialog, QSpinBox, QSlider, QStackedWidget, QMessageBox)

import numpy as np

from ..model import JOINT_TYPES, Motor, n_ddl

HELP_ROLE = {
    "axe": "Cliquer deux faces coaxiales (cylindres, cônes) ou des arêtes circulaires (axe du cercle) "
           "ou droites ; pour une glissière on peut aussi cliquer deux faces planes sécantes "
           "(l'axe est leur intersection).",
    "point": "Cliquer deux entités : le centre est le centre de la sphère ou du cercle (arête), "
             "un point de l'axe d'un cylindre, ou le point cliqué.",
    "plan": "Cliquer les deux faces planes en contact.",
    "axe_point": "Face 1 : cylindre (axe) ; face 2 : sphère (centre) de l'autre pièce.",
    "plan_ligne": "Face 1 : face plane ; face 2 : cylindre de l'autre pièce (ligne de contact).",
    "plan_point": "Face 1 : face plane ; face 2 : sphère ou point de contact de l'autre pièce.",
}


class JointPanel(QWidget):
    """Création / modification d'une liaison."""
    request_slot = Signal(int)          # attend une sélection dans la vue 3D (1 ou 2)
    accepted = Signal()
    cancelled = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.editing = None             # indice de la liaison modifiée (None = création)
        self.sel = {1: None, 2: None}
        self.slot = 1
        lay = QVBoxLayout(self)

        self.title = QLabel("<b>Nouvelle liaison</b>")
        lay.addWidget(self.title)
        form = QFormLayout()
        self.name = QLineEdit()
        form.addRow("Nom", self.name)
        self.type = QComboBox()
        for k, d in JOINT_TYPES.items():
            self.type.addItem(d["label"], k)
        form.addRow("Type", self.type)
        self.ddl = QLabel()
        form.addRow("Mobilités", self.ddl)
        lay.addLayout(form)
        self.help = QLabel()
        self.help.setWordWrap(True)
        self.help.setStyleSheet("color:#555; font-size:11px")
        lay.addWidget(self.help)

        gb = QGroupBox("Entités sélectionnées (clic dans la vue 3D)")
        g = QVBoxLayout(gb)
        h0 = QHBoxLayout()
        h0.addWidget(QLabel("Sélectionner :"))
        self.pick_mode = QComboBox()
        self.pick_mode.addItem("Faces et arêtes", "auto")
        self.pick_mode.addItem("Faces seulement", "faces")
        self.pick_mode.addItem("Arêtes seulement", "aretes")
        h0.addWidget(self.pick_mode, 1)
        g.addLayout(h0)
        self.lbl = {}
        self.btn = {}
        for s, col in ((1, "#e8413c"), (2, "#2f7fe0")):
            h = QHBoxLayout()
            b = QPushButton(f"Entité {s}")
            b.setCheckable(True)
            b.setStyleSheet(f"QPushButton:checked {{ background:{col}; color:white; font-weight:bold }}")
            b.clicked.connect(lambda _=False, s=s: self.set_slot(s))
            l = QLabel("—")
            l.setWordWrap(True)
            h.addWidget(b)
            h.addWidget(l, 1)
            g.addLayout(h)
            self.lbl[s], self.btn[s] = l, b
        lay.addWidget(gb)

        opt = QGroupBox("Options")
        f2 = QFormLayout(opt)
        self.flip = QCheckBox("Inverser le sens de l'axe z")
        f2.addRow(self.flip)
        self.align = QCheckBox("Aligner les entités (déplace la pièce 2 à l'assemblage)")
        self.align.setToolTip("Décoché : le repère de liaison est construit sur la face 1 et les pièces "
                              "gardent leur position actuelle (fichier STEP déjà assemblé).\n"
                              "Coché : chaque pièce garde sa propre entité ; « Assembler » amène "
                              "la pièce 2 en position.")
        f2.addRow(self.align)
        self.pitch = QDoubleSpinBox()
        self.pitch.setRange(-1000, 1000)
        self.pitch.setDecimals(3)
        self.pitch.setValue(1.0)
        self.pitch.setSuffix(" mm/tour")
        self.pitch_row = QLabel("Pas (hélicoïdale)")
        f2.addRow(self.pitch_row, self.pitch)
        lay.addWidget(opt)

        # --- moteur
        self.mot = QGroupBox("Motoriser cette liaison")
        self.mot.setCheckable(True)
        self.mot.setChecked(False)
        fm = QFormLayout(self.mot)
        self.mode = QComboBox()
        self.mode.addItem("Mouvement imposé", "mouvement")
        self.mode.addItem("Effort imposé (couple / force)", "effort")
        self.mode.setToolTip("Mouvement imposé : calcul cinématique, le couple moteur est un résultat.\n"
                             "Effort imposé : utilisable en dynamique directe, le mouvement est un résultat.")
        fm.addRow("Pilotage", self.mode)
        self.dof = QComboBox()
        fm.addRow("Mouvement", self.dof)
        self.law = QComboBox()
        self.law.addItem("Vitesse constante", "constante")
        self.law.addItem("Sinusoïdale", "sinus")
        self.law.addItem("Expression f(t)", "expression")
        self.law.addItem("Trapèze", "trapeze")
        self.law.addItem("Profil dessiné", "profil")
        fm.addRow("Loi", self.law)
        self.stack = QStackedWidget()
        w1 = QWidget(); f = QFormLayout(w1); f.setContentsMargins(0, 0, 0, 0)
        self.v = QDoubleSpinBox(); self.v.setRange(-1e6, 1e6); self.v.setDecimals(3); self.v.setValue(360)
        self.v_label = QLabel("Vitesse")
        f.addRow(self.v_label, self.v)
        w2 = QWidget(); f = QFormLayout(w2); f.setContentsMargins(0, 0, 0, 0)
        self.amp = QDoubleSpinBox(); self.amp.setRange(-1e6, 1e6); self.amp.setValue(30)
        self.freq = QDoubleSpinBox(); self.freq.setRange(0, 1e4); self.freq.setDecimals(3); self.freq.setValue(1)
        self.freq.setSuffix(" Hz")
        f.addRow("Amplitude", self.amp)
        f.addRow("Fréquence", self.freq)
        w3 = QWidget(); f = QFormLayout(w3); f.setContentsMargins(0, 0, 0, 0)
        self.expr = QLineEdit("90*(1-cos(pi*t))")
        self.expr.setToolTip("Fonctions : sin cos tan sqrt exp log abs pi min max clip where …\n"
                             "Variable : t (s). Résultat en degrés ou en mm.")
        f.addRow("f(t) =", self.expr)
        # --- trapèze
        w4 = QWidget(); f = QFormLayout(w4); f.setContentsMargins(0, 0, 0, 0)
        self.tform = f
        self.tmode = QComboBox()
        self.tmode.addItem("Vitesse de palier et durées", "vitesse")
        self.tmode.addItem("Déplacement et durée totale", "deplacement")
        self.tmode.setToolTip("Deux façons équivalentes de décrire le même trapèze de vitesse.")
        self.tV = QDoubleSpinBox(); self.tV.setRange(-1e7, 1e7); self.tV.setDecimals(3); self.tV.setValue(30)
        self.tV_label = QLabel("Vitesse de palier")
        self.tpal = QDoubleSpinBox(); self.tpal.setRange(0.0, 1e5); self.tpal.setDecimals(3); self.tpal.setValue(0.5)
        self.tpal.setSuffix(" s")
        self.tD = QDoubleSpinBox(); self.tD.setRange(-1e7, 1e7); self.tD.setDecimals(3); self.tD.setValue(90)
        self.tD_label = QLabel("Déplacement")
        self.t0 = QDoubleSpinBox(); self.t0.setRange(0, 1e5); self.t0.setDecimals(3); self.t0.setSuffix(" s")
        self.tT = QDoubleSpinBox(); self.tT.setRange(0.001, 1e5); self.tT.setDecimals(3); self.tT.setValue(1.0)
        self.tT.setSuffix(" s")
        self.ta = QDoubleSpinBox(); self.ta.setRange(0.0, 1e5); self.ta.setDecimals(3); self.ta.setValue(0.25)
        self.ta.setSuffix(" s")
        self.td = QDoubleSpinBox(); self.td.setRange(0.0, 1e5); self.td.setDecimals(3); self.td.setValue(0.25)
        self.td.setSuffix(" s")
        self.tpause = QDoubleSpinBox(); self.tpause.setRange(0, 1e5); self.tpause.setDecimals(3)
        self.tpause.setSuffix(" s")
        self.tret = QCheckBox("Aller-retour")
        self.tcyc = QCheckBox("Répéter (cycle)")
        f.addRow("Saisie", self.tmode)
        f.addRow("Début t0", self.t0)
        f.addRow("Durée d'accélération", self.ta)
        f.addRow(self.tV_label, self.tV)
        f.addRow("Durée du palier", self.tpal)
        f.addRow(self.tD_label, self.tD)
        f.addRow("Durée totale du mouvement", self.tT)
        f.addRow("Durée de décélération", self.td)
        f.addRow("Pause avant retour / cycle", self.tpause)
        hh = QHBoxLayout(); hh.addWidget(self.tret); hh.addWidget(self.tcyc)
        f.addRow(hh)
        self.tinfo = QLabel()
        self.tinfo.setStyleSheet("color:#1f5fd1; font-size:11px")
        self.tinfo.setWordWrap(True)
        f.addRow(self.tinfo)
        for w in (self.tD, self.tT, self.ta, self.td, self.tV, self.tpal):
            w.valueChanged.connect(self._trap_info)
        self.tmode.currentIndexChanged.connect(self._trap_mode)
        # --- profil dessiné
        w5 = QWidget(); f = QVBoxLayout(w5); f.setContentsMargins(0, 0, 0, 0)
        self.prof_params = {"pts": [[0.0, 0.0], [0.2, 360.0], [0.8, 360.0], [1.0, 0.0]], "cycle": False}
        bp = QPushButton("Dessiner le profil…")
        bp.clicked.connect(self._edit_profile)
        f.addWidget(bp)
        self.prof_lbl = QLabel()
        self.prof_lbl.setWordWrap(True)
        self.prof_lbl.setStyleSheet("color:#555; font-size:11px")
        f.addWidget(self.prof_lbl)
        for w in (w1, w2, w3, w4, w5):
            self.stack.addWidget(w)
        fm.addRow(self.stack)
        self.law_unit = QLabel()
        self.law_unit.setStyleSheet("color:#555; font-size:11px")
        self.law_unit.setWordWrap(True)
        fm.addRow(self.law_unit)
        self.rel = QCheckBox("Loi relative à la position de départ")
        self.rel.setChecked(True)
        self.rel.setToolTip("Coché : la loi part de la position du mécanisme au début du calcul.\n"
                            "Décoché : la loi est comptée depuis la position où la liaison a été créée.")
        fm.addRow(self.rel)
        bprev = QPushButton("Aperçu de la loi…")
        bprev.clicked.connect(self._preview)
        fm.addRow(bprev)
        self.preview_T = 1.0
        lay.addWidget(self.mot)

        # --- motoréducteur (dans le groupe moteur)
        self.red = QGroupBox("Motoréducteur (moteur + réducteur sur cette liaison)")
        self.red.setCheckable(True)
        self.red.setChecked(False)
        fr = QFormLayout(self.red)
        self.rN = _spin(0.001, 1e6, 100.0, 3)
        self.rN.setToolTip("N = ω_moteur / ω_sortie (ex. 100 pour un réducteur 100:1). N < 1 : multiplicateur.")
        fr.addRow("Rapport de réduction N", self.rN)
        self.reta = _spin(0.01, 1.0, 0.9, 3)
        fr.addRow("Rendement η", self.reta)
        self.rJm = _spin(0.0, 100.0, 0.0, 6, " kg·m²")
        self.rJm.setToolTip("Inertie du rotor du moteur (et de l'arbre d'entrée). Ramenée en sortie : η·Jm·N².")
        fr.addRow("Inertie du rotor Jm", self.rJm)
        self.rside = QComboBox()
        self.rside.addItem("côté moteur (vitesse du moteur)", "moteur")
        self.rside.addItem("côté sortie (mouvement de la liaison)", "sortie")
        fr.addRow("Loi exprimée", self.rside)
        self.rinfo = QLabel()
        self.rinfo.setWordWrap(True)
        self.rinfo.setStyleSheet("color:#1f5fd1; font-size:11px")
        fr.addRow(self.rinfo)
        for w in (self.rN, self.reta, self.rJm):
            w.valueChanged.connect(self._red_info)
        self.rside.currentIndexChanged.connect(self._red_info)
        self.mot.layout().addRow(self.red)

        # --- frottement
        self.fri = QGroupBox("Frottement dans la liaison")
        self.fri.setCheckable(True)
        self.fri.setChecked(False)
        ff = QFormLayout(self.fri)
        self.fC0 = _spin(0, 1e7, 0.0, 4, " N·m")
        self.ffr = _spin(0, 1e7, 0.0, 4, " N·m·s/rad")
        self.fmur = _spin(0, 5, 0.0, 3)
        self.frr = _spin(0, 1e5, 10.0, 2, " mm")
        self.fF0 = _spin(0, 1e7, 0.0, 3, " N")
        self.fft = _spin(0, 1e7, 0.0, 3, " N·s/m")
        self.fmut = _spin(0, 5, 0.0, 3)
        self.f_rot_lbl = QLabel("<b>Rotation</b> : C = C0 + μ·r·N + f·ω")
        self.f_tr_lbl = QLabel("<b>Translation</b> : F = F0 + μ·N + f·v")
        self.frows = {"rot": [], "tr": []}
        ff.addRow(self.f_rot_lbl)
        for lab, w in (("Couple sec C0", self.fC0), ("Coefficient μ", self.fmur), ("Rayon du palier r", self.frr),
                       ("Frottement visqueux f", self.ffr)):
            ff.addRow(lab, w)
            self.frows["rot"].append(w)
        ff.addRow(self.f_tr_lbl)
        for lab, w in (("Effort sec F0", self.fF0), ("Coefficient μ", self.fmut), ("Frottement visqueux f", self.fft)):
            ff.addRow(lab, w)
            self.frows["tr"].append(w)
        self.fform = ff
        fn = QLabel("N : charge radiale transmise par la liaison (calculée). Le frottement s'oppose au mouvement "
                    "relatif de la pièce 2 par rapport à la pièce 1.")
        fn.setWordWrap(True)
        fn.setStyleSheet("color:#555; font-size:11px")
        ff.addRow(fn)
        lay.addWidget(self.fri)

        h = QHBoxLayout()
        self.ok = QPushButton("Créer la liaison")
        self.ok.setDefault(True)
        cancel = QPushButton("Fermer")
        h.addWidget(self.ok)
        h.addWidget(cancel)
        lay.addLayout(h)
        lay.addStretch(1)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color:#b00020")
        lay.addWidget(self.status)

        self.type.currentIndexChanged.connect(self._type_changed)
        self.law.currentIndexChanged.connect(lambda i: self.stack.setCurrentIndex(i))
        self.dof.currentIndexChanged.connect(self._unit_changed)
        self.mode.currentIndexChanged.connect(self._unit_changed)
        self.ok.clicked.connect(self.accepted.emit)
        cancel.clicked.connect(self.cancelled.emit)
        self._type_changed()
        self._trap_mode()

    # ------------------------------------------------------------
    def jtype(self):
        return self.type.currentData()

    def _type_changed(self):
        t = self.jtype()
        d = JOINT_TYPES[t]
        self.ddl.setText(f"{n_ddl(t)} ddl : {d['ddl']}")
        self.help.setText(HELP_ROLE[d["role"]])
        self.pitch.setVisible(t == "helicoidale")
        self.pitch_row.setVisible(t == "helicoidale")
        self.dof.clear()
        for m in d["motors"]:
            self.dof.addItem("Rotation autour de z" if m == "rotation" else "Translation selon z", m)
        self.mot.setEnabled(bool(d["motors"]))
        if not d["motors"]:
            self.mot.setChecked(False)
        from ..model import FRICTION_ROT, FRICTION_TR
        rot, tr = t in FRICTION_ROT, t in FRICTION_TR
        self.fri.setVisible(rot or tr)
        if not (rot or tr):
            self.fri.setChecked(False)
        set_row_visible(self.fform, self.f_rot_lbl, rot)
        set_row_visible(self.fform, self.f_tr_lbl, tr)
        for w in self.frows["rot"]:
            set_row_visible(self.fform, w, rot)
        for w in self.frows["tr"]:
            set_row_visible(self.fform, w, tr)
        self._unit_changed()

    def _red_info(self, *_):
        N, eta = self.rN.value(), self.reta.value()
        if self.mode.currentData() == "effort":
            self.rinfo.setText(f"Couple en sortie ≈ couple moteur × N × η = couple moteur × {N * eta:.4g} "
                               f"(moteur entraînant). Inertie ramenée : {eta * self.rJm.value() * N * N:.4g} kg·m².")
        elif self.rside.currentData() == "moteur":
            self.rinfo.setText(f"La loi est celle du moteur ; la liaison tourne {N:g} fois moins vite. "
                               f"Ex. : 1 500 tr/min moteur → {1500 / N:.4g} tr/min en sortie.")
        else:
            self.rinfo.setText(f"La loi est celle de la sortie ; le moteur tourne {N:g} fois plus vite.")

    def _unit_changed(self):
        rot = self.dof.currentData() != "translation"
        self.red.setVisible(rot)
        self.rel.setEnabled(self.mode.currentData() != "effort")
        self.rside.setEnabled(self.mode.currentData() != "effort")
        if hasattr(self, "rinfo"):
            self._red_info()
        if self.mode.currentData() == "effort":
            u = "N·m" if rot else "N"
            self.v.setSuffix(f" {u}")
            self.v_label.setText("Valeur constante")
            self.amp.setSuffix(f" {u}")
            self.law_unit.setText(f"{'Couple' if rot else 'Force'} en {u}, exercé par la pièce 1 sur la pièce 2 "
                                  "selon +z. Calcul : « Dynamique directe ». Trapèze et profil : forme de "
                                  "l'effort.")
            self.tD_label.setText("Effort maximal")
            self.tD.setSuffix(f" {u}")
            self.tV_label.setText("Effort de palier")
            self.tV.setSuffix(f" {u}")
        else:
            u = "°" if rot else "mm"
            self.v.setSuffix(f" {u}/s")
            self.v_label.setText("Vitesse")
            self.amp.setSuffix(f" {u}")
            self.law_unit.setText(f"Consigne en {u}, relative à la position de définition de la liaison. "
                                  "Trapèze et profil dessiné : profil de la vitesse.")
            self.tD_label.setText("Déplacement")
            self.tD.setSuffix(f" {u}")
            self.tV_label.setText("Vitesse de palier")
            self.tV.setSuffix(f" {u}/s")
        self._trap_info()
        self._prof_summary()

    def _unit_names(self):
        rot = self.dof.currentData() != "translation"
        if self.mode.currentData() == "effort":
            return ("N·m" if rot else "N"), True
        return ("°/s" if rot else "mm/s"), False

    def _trap_mode(self, *_):
        """Change de mode de saisie en conservant le même trapèze."""
        f = self.tform
        vit = self.tmode.currentData() == "vitesse"
        _, eff = self._unit_names()
        ta, td = self.ta.value(), self.td.value()
        for w in (self.tV, self.tpal, self.tD, self.tT):
            w.blockSignals(True)
        if vit and getattr(self, "_tmode_prev", "vitesse") != "vitesse":
            from ..laws import trapeze_info
            T = self.tT.value()
            self.tpal.setValue(max(T - ta - td, 0.0))
            self.tV.setValue(self.tD.value() if eff else trapeze_info(
                {"D": self.tD.value(), "T": T, "ta": ta, "td": td})[0])
        elif not vit and getattr(self, "_tmode_prev", "vitesse") == "vitesse":
            p = self._trap_params("vitesse")
            self.tD.setValue(p["D"])
            self.tT.setValue(p["T"])
        for w in (self.tV, self.tpal, self.tD, self.tT):
            w.blockSignals(False)
        self._tmode_prev = self.tmode.currentData()
        for w, show in ((self.tV, vit), (self.tpal, vit), (self.tD, not vit), (self.tT, not vit)):
            set_row_visible(f, w, show)
        self._trap_info()

    def _trap_info(self, *_):
        from ..laws import trapeze_info
        p = self._trap_params()
        u, eff = self._unit_names()
        b = u.split("/")[0]
        if eff:
            self.tinfo.setText(f"Effort maximal {p['D']:.4g} {u} · montée en {p['ta']:g} s, descente en "
                               f"{p['td']:g} s · durée totale {p['T']:.4g} s.")
            return
        V, a1, a2 = trapeze_info(p)
        warn = " ⚠ ta + td > durée totale : durées réduites" if p["ta"] + p["td"] > p["T"] + 1e-12 else ""
        if self.tmode.currentData() == "vitesse":
            head = f"Déplacement total {p['D']:.4g} {b} · durée totale {p['T']:.4g} s"
        else:
            head = f"Vitesse de palier {V:.4g} {u}"
        self.tinfo.setText(f"{head} · accélération {a1:.4g} {b}/s² · décélération {a2:.4g} {b}/s²{warn}")

    def _trap_params(self, mode=None):
        ta, td = self.ta.value(), self.td.value()
        mode = mode or self.tmode.currentData()
        p = {"t0": self.t0.value(), "ta": ta, "td": td, "pause": self.tpause.value(),
             "retour": self.tret.isChecked(), "cycle": self.tcyc.isChecked(),
             "saisie": mode, "V": self.tV.value(), "tpal": self.tpal.value()}
        if mode == "vitesse":
            _, eff = self._unit_names()
            V, tp = self.tV.value(), self.tpal.value()
            p["T"] = max(ta + tp + td, 1e-6)
            p["D"] = V if eff else V * (tp + 0.5 * (ta + td))
        else:
            p["T"], p["D"] = self.tT.value(), self.tD.value()
        return p

    def _prof_summary(self):
        u, eff = self._unit_names()
        pts = self.prof_params.get("pts", [])
        self.prof_lbl.setText(f"{len(pts)} points · {'effort' if eff else 'vitesse'} en {u}"
                              + (" · cycle" if self.prof_params.get("cycle") else ""))

    def _edit_profile(self):
        from .profile_editor import ProfileDialog
        u, eff = self._unit_names()
        dlg = ProfileDialog(self.prof_params.get("pts"), u, eff, self.prof_params.get("cycle", False), self)
        if dlg.exec():
            self.prof_params = dlg.result_params()
            self._prof_summary()

    def _preview(self):
        from .profile_editor import LawPreviewDialog
        m = self.motor(force=True)
        try:
            m.value(0.0)
        except Exception as e:
            self.status.setText(f"Loi invalide : {e}")
            return
        LawPreviewDialog(m, self.preview_T, self).exec()

    def set_slot(self, s):
        self.slot = s
        for k, b in self.btn.items():
            b.setChecked(k == s)
        self.request_slot.emit(s)

    def set_selection(self, slot, sel, text):
        self.sel[slot] = sel
        self.lbl[slot].setText(text)

    def reset(self, name, jtype="pivot"):
        self.editing = None
        self.title.setText("<b>Nouvelle liaison</b>")
        self.ok.setText("Créer la liaison")
        self.name.setText(name)
        self.type.setCurrentIndex(list(JOINT_TYPES).index(jtype))
        for s in (1, 2):
            self.set_selection(s, None, "—")
        self.flip.setChecked(False)
        self.align.setChecked(False)
        self.mot.setChecked(False)
        self.mode.setCurrentIndex(0)
        self.rel.setChecked(True)
        self.red.setChecked(False)
        self.fri.setChecked(False)
        self.status.clear()
        self.set_slot(1)

    def load_joint(self, idx, j, desc_i, desc_j, sel1=None, sel2=None):
        self.editing = idx
        self.title.setText(f"<b>Modifier : {j.name}</b>")
        self.ok.setText("Appliquer")
        self.name.setText(j.name)
        self.type.setCurrentIndex(list(JOINT_TYPES).index(j.jtype))
        self.set_selection(1, sel1, desc_i)
        self.set_selection(2, sel2, desc_j)
        self.pitch.setValue(j.pitch * 1e3)
        self.flip.setChecked(False)
        self.align.setChecked(False)
        self.mot.setChecked(j.motor is not None)
        if j.motor:
            self.rel.setChecked(bool(getattr(j.motor, "relative", False)))
            self.mode.setCurrentIndex(max(self.mode.findData(j.motor.mode), 0))
            i = self.dof.findData(j.motor.dof)
            self.dof.setCurrentIndex(max(i, 0))
            self.law.setCurrentIndex(self.law.findData(j.motor.law))
            p = j.motor.params
            if j.motor.law == "trapeze":
                self.tmode.blockSignals(True)
                self.tmode.setCurrentIndex(max(self.tmode.findData(p.get("saisie", "deplacement")), 0))
                self.tmode.blockSignals(False)
                self._tmode_prev = self.tmode.currentData()
                for w, k in ((self.tD, "D"), (self.t0, "t0"), (self.tT, "T"), (self.ta, "ta"), (self.td, "td"),
                             (self.tpause, "pause"), (self.tV, "V"), (self.tpal, "tpal")):
                    w.setValue(p.get(k, w.value()))
                self._trap_mode()
                self.tret.setChecked(bool(p.get("retour")))
                self.tcyc.setChecked(bool(p.get("cycle")))
            if j.motor.law == "profil":
                self.prof_params = {"pts": [list(x) for x in p.get("pts", [])], "cycle": bool(p.get("cycle"))}
                self._prof_summary()
            self.v.setValue(p.get("v", 360))
            self.amp.setValue(p.get("a", 30))
            self.freq.setValue(p.get("f", 1))
            self.expr.setText(j.motor.expr or self.expr.text())
            r = j.motor.reducer
            self.red.setChecked(bool(r))
            if r:
                self.rN.setValue(r.get("N", 100.0))
                self.reta.setValue(r.get("eta", 0.9))
                self.rJm.setValue(r.get("Jm", 0.0))
                self.rside.setCurrentIndex(max(self.rside.findData(r.get("cote", "moteur")), 0))
        else:
            self.red.setChecked(False)
        f = j.friction or {}
        self.fri.setChecked(bool(j.friction))
        pr, pt = f.get("rot", {}), f.get("tr", {})
        self.fC0.setValue(pr.get("C0", 0.0)); self.ffr.setValue(pr.get("f", 0.0))
        self.fmur.setValue(pr.get("mu", 0.0)); self.frr.setValue(pr.get("r", 0.01) * 1e3)
        self.fF0.setValue(pt.get("F0", 0.0)); self.fft.setValue(pt.get("f", 0.0)); self.fmut.setValue(pt.get("mu", 0.0))
        self.status.clear()

    def motor(self, force=False):
        if not force and (not self.mot.isChecked() or not self.mot.isEnabled()):
            return None
        law = self.law.currentData()
        params = {"v": self.v.value(), "a": self.amp.value(), "f": self.freq.value()}
        if law == "trapeze":
            params = self._trap_params()
        elif law == "profil":
            params = {"pts": [list(x) for x in self.prof_params["pts"]], "cycle": self.prof_params.get("cycle", False)}
        dof = self.dof.currentData() or "rotation"
        red = None
        if self.red.isChecked() and dof == "rotation":
            red = {"N": self.rN.value(), "eta": self.reta.value(), "Jm": self.rJm.value(),
                   "cote": self.rside.currentData() if self.mode.currentData() != "effort" else "moteur"}
        return Motor(dof=dof, law=law,
                     params=params,
                     expr=self.expr.text() if law == "expression" else "", mode=self.mode.currentData(),
                     reducer=red, relative=self.rel.isChecked())

    def friction(self):
        if not self.fri.isChecked() or not self.fri.isVisible():
            return None
        return {"rot": {"C0": self.fC0.value(), "f": self.ffr.value(), "mu": self.fmur.value(),
                        "r": self.frr.value() * 1e-3},
                "tr": {"F0": self.fF0.value(), "f": self.fft.value(), "mu": self.fmut.value()}}


class BodyDialog(QDialog):
    def __init__(self, body, parent=None):
        super().__init__(parent)
        self.setWindowTitle(f"Propriétés – {body.name}")
        self.body = body
        self.color = QColor.fromRgbF(*body.color)
        f = QFormLayout(self)
        self.name = QLineEdit(body.name)
        f.addRow("Nom", self.name)
        self.fixed = QCheckBox("Pièce fixe (bâti)")
        self.fixed.setChecked(body.fixed)
        f.addRow(self.fixed)
        self.rho = QDoubleSpinBox()
        self.rho.setRange(0.001, 1e6)
        self.rho.setDecimals(1)
        self.rho.setValue(body.density)
        self.rho.setSuffix(" kg/m³")
        f.addRow("Masse volumique", self.rho)
        self.mass = QLabel()
        f.addRow("Masse", self.mass)
        self.rho.valueChanged.connect(self._upd)
        self.cbtn = QPushButton()
        self.cbtn.clicked.connect(self._pick)
        f.addRow("Couleur", self.cbtn)
        I = body.inertia
        f.addRow("Volume", QLabel(f"{body.volume * 1e6:.3f} cm³"))
        f.addRow("CdG (global)", QLabel("(" + ", ".join(f"{v * 1e3:.2f}" for v in body.r) + ") mm"))
        self.inert = QLabel()
        f.addRow("Inertie au CdG", self.inert)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        f.addRow(bb)
        self._upd()
        self._col()

    def _upd(self):
        m = self.rho.value() * self.body.volume
        self.mass.setText(f"{m:.4f} kg")
        I = self.rho.value() * self.body.inertia_unit
        self.inert.setText("<pre style='margin:0'>" + "\n".join(
            " ".join(f"{v:11.3e}" for v in row) for row in I) + "</pre> kg·m² (axes globaux initiaux)")

    def _col(self):
        self.cbtn.setStyleSheet(f"background:{self.color.name()}")

    def _pick(self):
        c = QColorDialog.getColor(self.color, self)
        if c.isValid():
            self.color = c
            self._col()

    def apply(self):
        b = self.body
        b.name = self.name.text().strip() or b.name
        b.fixed = self.fixed.isChecked()
        b.density = self.rho.value()
        b.color = (self.color.redF(), self.color.greenF(), self.color.blueF())


class SimPanel(QWidget):
    assemble = Signal()
    analyse = Signal()
    compute = Signal()
    reset = Signal()
    play_toggled = Signal(bool)
    frame_changed = Signal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        g1 = QGroupBox("Modèle")
        v = QHBoxLayout(g1)
        b = QPushButton("Assembler")
        b.setToolTip("Résout les équations de liaison (positionnement géométrique)")
        b.clicked.connect(self.assemble.emit)
        v.addWidget(b)
        b = QPushButton("Mobilité")
        b.setToolTip("Mobilité / hyperstatisme (F6)")
        b.clicked.connect(self.analyse.emit)
        v.addWidget(b)
        b = QPushButton("Position initiale")
        b.clicked.connect(self.reset.emit)
        v.addWidget(b)
        lay.addWidget(g1)

        g2 = QGroupBox("Simulation")
        f = QFormLayout(g2)
        self.T = QDoubleSpinBox()
        self.T.setRange(0.001, 1e5)
        self.T.setDecimals(3)
        self.T.setValue(1.0)
        self.T.setSuffix(" s")
        f.addRow("Durée", self.T)
        self.N = QSpinBox()
        self.N.setRange(2, 100000)
        self.N.setValue(200)
        f.addRow("Nombre de pas", self.N)
        self.kind = QComboBox()
        self.kind.addItem("Cinématique + efforts quasi-statiques", ("cinematique", False))
        self.kind.addItem("Cinématique + dynamique inverse", ("cinematique", True))
        self.kind.addItem("Dynamique directe (efforts imposés)", ("dynamique", True))
        self.kind.setToolTip("Cinématique : mouvement imposé par les moteurs ; les efforts (liaisons, "
                             "couple moteur) sont calculés sans (quasi-statique) ou avec les effets d'inertie.\n"
                             "Dynamique directe : le mouvement résulte des efforts (pesanteur, efforts, "
                             "ressorts, moteurs en effort).")
        f.addRow("Calcul", self.kind)
        self.dt = QDoubleSpinBox()
        self.dt.setRange(0.001, 1000)
        self.dt.setDecimals(3)
        self.dt.setValue(2.0)
        self.dt.setSuffix(" ms")
        self.dt.setToolTip("Pas d'intégration maximal (dynamique directe). Réduire pour des ressorts raides.")
        self.dt_label = QLabel("Pas d'intégration")
        f.addRow(self.dt_label, self.dt)
        self.kind.currentIndexChanged.connect(self._kind)
        b = QPushButton("Calculer")
        b.setStyleSheet("font-weight:bold")
        b.clicked.connect(self.compute.emit)
        f.addRow(b)
        lay.addWidget(g2)
        self._kind()

        lay.addStretch(1)
        g3 = QWidget()               # barre d'animation (placée dans une barre d'outils)
        self.anim = g3
        h = QHBoxLayout(g3)
        h.setContentsMargins(4, 0, 4, 0)
        self.play = QPushButton("▶ Lecture")
        self.play.setCheckable(True)
        self.play.toggled.connect(self._toggled)
        h.addWidget(self.play)
        self.speed = QComboBox()
        for s in ("0.1", "0.25", "0.5", "1", "2", "4"):
            self.speed.addItem(f"× {s}", float(s))
        self.speed.setCurrentIndex(3)
        h.addWidget(self.speed)
        self.setstart = QPushButton("Définir comme départ")
        self.setstart.setToolTip("La position affichée devient la position de départ du mécanisme")
        self.setstart.setStyleSheet("padding:2px 10px")
        h.addWidget(self.setstart)
        self.loop = QCheckBox("Boucle")
        self.loop.setChecked(True)
        h.addWidget(self.loop)
        self.tlabel = QLabel("t = —")
        self.tlabel.setMinimumWidth(110)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setEnabled(False)
        self.slider.setMinimumWidth(300)
        self.slider.valueChanged.connect(self.frame_changed.emit)
        h.addWidget(self.slider, 1)
        h.addWidget(self.tlabel)

    def _kind(self):
        dyn = self.kind.currentData()[0] == "dynamique"
        self.dt.setVisible(dyn)
        self.dt_label.setVisible(dyn)

    def _toggled(self, on):
        self.play.setText("❚❚ Pause" if on else "▶ Lecture")
        self.play_toggled.emit(on)


class MovePanel(QWidget):
    """Déplacement libre d'une pièce (souris ou pas à pas)."""
    step = Signal(str, int, float)      # "t" ou "r", axe 0..2, valeur (m ou rad)
    body_changed = Signal(int)
    mouse_toggled = Signal(bool)
    reset_import = Signal()
    closed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.addWidget(QLabel("<b>Déplacer une pièce</b>"))
        f = QFormLayout()
        self.body = QComboBox()
        self.body.currentIndexChanged.connect(lambda i: self.body_changed.emit(self.body.currentData())
                                              if self.body.currentData() is not None else None)
        f.addRow("Pièce", self.body)
        lay.addLayout(f)
        self.mouse = QCheckBox("Déplacement à la souris")
        self.mouse.setChecked(True)
        self.mouse.toggled.connect(self.mouse_toggled.emit)
        lay.addWidget(self.mouse)
        hl = QLabel("Cliquer-glisser une pièce :<br>· <b>glisser</b> : translation dans le plan de l'écran"
                    "<br>· <b>Maj + glisser</b> : rotation libre<br>· <b>Ctrl + glisser</b> : rotation "
                    "autour de l'axe de visée<br>Glisser dans le vide : orientation de la vue.")
        hl.setWordWrap(True)
        hl.setStyleSheet("color:#555; font-size:11px")
        lay.addWidget(hl)

        gt = QGroupBox("Pas à pas (axes globaux, rotation autour du CdG)")
        from qtpy.QtWidgets import QGridLayout
        g = QGridLayout(gt)
        self.dt = QDoubleSpinBox(); self.dt.setRange(0.001, 1e5); self.dt.setValue(5.0); self.dt.setSuffix(" mm")
        self.dr = QDoubleSpinBox(); self.dr.setRange(0.01, 360); self.dr.setValue(15.0); self.dr.setSuffix(" °")
        g.addWidget(QLabel("Pas translation"), 0, 0, 1, 2)
        g.addWidget(self.dt, 0, 2, 1, 2)
        g.addWidget(QLabel("Pas rotation"), 1, 0, 1, 2)
        g.addWidget(self.dr, 1, 2, 1, 2)
        for a, n in enumerate("XYZ"):
            for c, (kind, sgn, txt) in enumerate((("t", -1, f"{n} −"), ("t", 1, f"{n} +"),
                                                  ("r", -1, f"R{n.lower()} −"), ("r", 1, f"R{n.lower()} +"))):
                b = QPushButton(txt)
                b.setAutoRepeat(True)
                b.clicked.connect(lambda _=False, k=kind, a=a, s=sgn: self._step(k, a, s))
                g.addWidget(b, 2 + a, c)
        lay.addWidget(gt)
        b = QPushButton("Revenir à la position d'import")
        b.clicked.connect(self.reset_import.emit)
        lay.addWidget(b)
        note = QLabel("Après un déplacement, les liaisons existantes peuvent ne plus être respectées : "
                      "« Assembler » (F5) referme le mécanisme.")
        note.setWordWrap(True)
        note.setStyleSheet("color:#555; font-size:11px")
        lay.addWidget(note)
        c = QPushButton("Fermer")
        c.clicked.connect(self.closed.emit)
        lay.addWidget(c)
        lay.addStretch(1)

    def _step(self, kind, axis, sgn):
        v = self.dt.value() * 1e-3 if kind == "t" else np.radians(self.dr.value())
        self.step.emit(kind, axis, sgn * v)

    def set_bodies(self, names, current):
        self.body.blockSignals(True)
        self.body.clear()
        for k, n in enumerate(names):
            self.body.addItem(n, k)
        if current is not None and current < len(names):
            self.body.setCurrentIndex(current)
        self.body.blockSignals(False)

    def set_current(self, k):
        self.body.blockSignals(True)
        self.body.setCurrentIndex(k)
        self.body.blockSignals(False)


def _spin(lo, hi, val, dec=3, suffix=""):
    w = QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setDecimals(dec)
    w.setValue(val)
    if suffix:
        w.setSuffix(suffix)
    return w


class ElementPanel(QWidget):
    """Création d'un point suivi, d'un effort extérieur ou d'un ressort-amortisseur."""
    request_slot = Signal(int)
    accepted = Signal()
    cancelled = Signal()
    use_length = Signal()

    KINDS = (("point", "Point suivi (trajectoire, vitesse, accélération)"),
             ("force", "Effort extérieur (force / moment)"),
             ("spring", "Ressort – amortisseur"))

    def __init__(self, parent=None):
        super().__init__(parent)
        self.editing = None
        self.sel = {1: None, 2: None}
        self.slot = 1
        lay = QVBoxLayout(self)
        self.title = QLabel("<b>Nouvel élément</b>")
        lay.addWidget(self.title)
        f = QFormLayout()
        self.kind = QComboBox()
        for k, t in self.KINDS:
            self.kind.addItem(t, k)
        f.addRow("Type", self.kind)
        self.name = QLineEdit()
        f.addRow("Nom", self.name)
        lay.addLayout(f)
        gb = QGroupBox("Point(s) – clic dans la vue 3D")
        g = QVBoxLayout(gb)
        self.center = QCheckBox("Utiliser le centre de l'entité (sphère, cercle, axe)")
        self.center.setChecked(True)
        g.addWidget(self.center)
        self.lbl, self.btn = {}, {}
        for s_, col in ((1, "#e8413c"), (2, "#2f7fe0")):
            h = QHBoxLayout()
            b = QPushButton(f"Point {s_}")
            b.setCheckable(True)
            b.setStyleSheet(f"QPushButton:checked {{ background:{col}; color:white; font-weight:bold }}")
            b.clicked.connect(lambda _=False, s_=s_: self.set_slot(s_))
            l = QLabel("—")
            l.setWordWrap(True)
            h.addWidget(b)
            h.addWidget(l, 1)
            g.addLayout(h)
            self.lbl[s_], self.btn[s_] = l, b
        lay.addWidget(gb)

        self.stack = QStackedWidget()
        w0 = QLabel("Les grandeurs du point (position, vitesse, accélération) seront disponibles dans les "
                    "courbes ; sa trajectoire est tracée en 3D.")
        w0.setWordWrap(True)
        w1 = QWidget(); f1 = QFormLayout(w1)
        self.F = [_spin(-1e9, 1e9, 0.0, 3, " N") for _ in range(3)]
        self.M = [_spin(-1e9, 1e9, 0.0, 4, " N·m") for _ in range(3)]
        for c, w in zip("xyz", self.F):
            f1.addRow(f"F{c}", w)
        for c, w in zip("xyz", self.M):
            f1.addRow(f"M{c}", w)
        self.local = QCheckBox("Composantes dans le repère de la pièce (effort suiveur)")
        f1.addRow(self.local)
        self.fexpr = QLineEdit("1")
        self.fexpr.setToolTip("Facteur multiplicatif f(t), ex. : 1, t, sin(2*pi*t), where(t<0.5, 0, 1)")
        f1.addRow("× f(t)", self.fexpr)
        w2 = QWidget(); f2 = QFormLayout(w2)
        self.k = _spin(0, 1e9, 10.0, 4, " N/mm")
        self.L0 = _spin(0, 1e6, 0.0, 3, " mm")
        self.c = _spin(0, 1e9, 0.0, 4, " N·s/m")
        f2.addRow("Raideur k", self.k)
        h = QHBoxLayout()
        h.addWidget(self.L0, 1)
        bl = QPushButton("= longueur actuelle")
        bl.clicked.connect(self.use_length.emit)
        h.addWidget(bl)
        f2.addRow("Longueur libre L0", h)
        f2.addRow("Amortissement c", self.c)
        n = QLabel("Point 1 et point 2 sur deux pièces (le bâti est possible). Tension T = k(L − L0) + c·dL/dt.")
        n.setWordWrap(True)
        n.setStyleSheet("color:#555; font-size:11px")
        f2.addRow(n)
        for w in (w0, w1, w2):
            self.stack.addWidget(w)
        lay.addWidget(self.stack)
        h = QHBoxLayout()
        self.ok = QPushButton("Créer")
        self.ok.clicked.connect(self.accepted.emit)
        c = QPushButton("Fermer")
        c.clicked.connect(self.cancelled.emit)
        h.addWidget(self.ok)
        h.addWidget(c)
        lay.addLayout(h)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setStyleSheet("color:#b00020")
        lay.addWidget(self.status)
        lay.addStretch(1)
        self.kind.currentIndexChanged.connect(self._kind)
        self._kind()

    def ekind(self):
        return self.kind.currentData()

    def _kind(self):
        i = self.kind.currentIndex()
        self.stack.setCurrentIndex(i)
        two = self.ekind() == "spring"
        self.btn[2].setVisible(two)
        self.lbl[2].setVisible(two)

    def set_slot(self, s_):
        self.slot = s_
        for k, b in self.btn.items():
            b.setChecked(k == s_)
        self.request_slot.emit(s_)

    def set_selection(self, slot, sel, text):
        self.sel[slot] = sel
        self.lbl[slot].setText(text)

    def reset(self, kind, name):
        self.editing = None
        self.title.setText("<b>Nouvel élément</b>")
        self.ok.setText("Créer")
        self.kind.setEnabled(True)
        self.kind.setCurrentIndex([k for k, _ in self.KINDS].index(kind))
        self.name.setText(name)
        for s_ in (1, 2):
            self.set_selection(s_, None, "—")
        self.status.clear()
        self.set_slot(1)


class GravityDialog(QDialog):
    def __init__(self, on, g, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Pesanteur")
        f = QFormLayout(self)
        self.on = QCheckBox("Prendre en compte la pesanteur")
        self.on.setChecked(on)
        f.addRow(self.on)
        self.g = [_spin(-1000, 1000, v, 4, " m/s²") for v in g]
        for c, w in zip("xyz", self.g):
            f.addRow(f"g{c}", w)
        h = QHBoxLayout()
        for txt, vec in (("−Z", (0, 0, -9.81)), ("−Y", (0, -9.81, 0)), ("−X", (-9.81, 0, 0))):
            b = QPushButton(f"g selon {txt}")
            b.clicked.connect(lambda _=False, vec=vec: [w.setValue(v) for w, v in zip(self.g, vec)])
            h.addWidget(b)
        f.addRow(h)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        f.addRow(bb)

    def values(self):
        return self.on.isChecked(), np.array([w.value() for w in self.g])


class CouplingDialog(QDialog):
    """Couplage entre les mouvements de deux liaisons : engrenage, réducteur, pignon-crémaillère, vis-écrou."""
    ROT = ("pivot", "pivot_glissant", "helicoidale")
    TR = ("glissiere", "pivot_glissant", "helicoidale")

    def __init__(self, mech, name, coupling=None, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Engrenage / couplage entre deux liaisons")
        self.mech = mech
        f = QFormLayout(self)
        intro = QLabel("Impose q<sub>sortie</sub> = k · q<sub>entrée</sub> entre deux liaisons existantes "
                       "(train d'engrenages, réducteur, poulies-courroie, pignon-crémaillère, vis-écrou). "
                       "Le couplage est idéal, sans pertes ; pour un rendement, utiliser l'option "
                       "« Motoréducteur » d'une liaison motorisée.")
        intro.setWordWrap(True)
        f.addRow(intro)
        self.name = QLineEdit(name)
        f.addRow("Nom", self.name)
        self.cb = {}
        for side, lab in (("in", "Entrée"), ("out", "Sortie")):
            j = QComboBox()
            for k, jt in enumerate(mech.joints):
                if jt.jtype in self.ROT + self.TR:
                    j.addItem(f"{jt.name} ({jt.type_label})", k)
            d = QComboBox()
            j.currentIndexChanged.connect(lambda _=0, j=j, d=d: self._dofs(j, d))
            d.currentIndexChanged.connect(self._units)
            h = QHBoxLayout()
            h.addWidget(j, 2)
            h.addWidget(d, 1)
            f.addRow(lab, h)
            self.cb[side] = (j, d)
        self.k = _spin(-1e6, 1e6, 1.0, 6)
        self.k_lab = QLabel("Rapport k")
        f.addRow(self.k_lab, self.k)
        gb = QGroupBox("Aide au calcul de k (engrenages)")
        g = QFormLayout(gb)
        self.z1 = QSpinBox(); self.z1.setRange(1, 10000); self.z1.setValue(20)
        self.z2 = QSpinBox(); self.z2.setRange(1, 10000); self.z2.setValue(80)
        self.ext = QCheckBox("Contact extérieur (inverse le sens de rotation)")
        self.ext.setChecked(True)
        self.mod = _spin(0.01, 100, 2.0, 2, " mm")
        g.addRow("Z roue d'entrée", self.z1)
        g.addRow("Z roue de sortie", self.z2)
        g.addRow(self.ext)
        g.addRow("Module m (pignon-crémaillère)", self.mod)
        b = QPushButton("Calculer k")
        b.clicked.connect(self._compute_k)
        g.addRow(b)
        self.help = gb
        f.addRow(gb)
        self.info = QLabel()
        self.info.setWordWrap(True)
        self.info.setStyleSheet("color:#1f5fd1; font-size:11px")
        f.addRow(self.info)
        self.k.valueChanged.connect(self._units)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.accepted.connect(self._ok)
        bb.rejected.connect(self.reject)
        f.addRow(bb)
        for side in ("in", "out"):
            self._dofs(*self.cb[side])
        if coupling is not None:
            for side, (jk, dof) in (("in", (coupling.j_in, coupling.dof_in)), ("out", (coupling.j_out, coupling.dof_out))):
                j, d = self.cb[side]
                j.setCurrentIndex(max(j.findData(jk), 0))
                d.setCurrentIndex(max(d.findData(dof), 0))
            self.k.setValue(coupling.k)
        elif self.cb["out"][0].count() > 1:
            self.cb["out"][0].setCurrentIndex(1)
        self._units()

    def _dofs(self, j, d):
        d.blockSignals(True)
        d.clear()
        k = j.currentData()
        if k is not None:
            t = self.mech.joints[k].jtype
            if t in self.ROT:
                d.addItem("rotation", "rotation")
            if t in self.TR:
                d.addItem("translation", "translation")
        d.blockSignals(False)
        self._units()

    def dofs(self):
        return self.cb["in"][1].currentData(), self.cb["out"][1].currentData()

    def _units(self, *_):
        a, b = self.dofs()
        k = self.k.value()
        if a == "rotation" and b == "rotation":
            self.k_lab.setText("k = ω sortie / ω entrée")
            txt = f"1 tour en entrée → {k:.4g} tour en sortie" + (" (sens inversé)" if k < 0 else "")
        elif a == "rotation":
            self.k_lab.setText("k (mm par tour d'entrée)")
            txt = f"1 tour en entrée → {k:.4g} mm en sortie (pignon-crémaillère : k = π·m·Z ; vis : pas)"
        elif b == "rotation":
            self.k_lab.setText("k (tours par mm d'entrée)")
            txt = f"1 mm en entrée → {k:.4g} tour en sortie"
        else:
            self.k_lab.setText("k = v sortie / v entrée")
            txt = f"1 mm en entrée → {k:.4g} mm en sortie"
        self.info.setText(txt)

    def _compute_k(self):
        a, b = self.dofs()
        if a == "rotation" and b == "rotation":
            self.k.setValue((-1 if self.ext.isChecked() else 1) * self.z1.value() / self.z2.value())
        elif a == "rotation" and b == "translation":
            self.k.setValue(np.pi * self.mod.value() * self.z1.value())
        elif a == "translation" and b == "rotation":
            self.k.setValue(1.0 / (np.pi * self.mod.value() * self.z2.value()))

    def _ok(self):
        ji, jo = self.cb["in"][0].currentData(), self.cb["out"][0].currentData()
        if ji is None or jo is None:
            QMessageBox.warning(self, "Couplage", "Il faut au moins deux liaisons pivot, glissière, pivot glissant "
                                                  "ou hélicoïdale.")
            return
        if ji == jo and self.dofs()[0] == self.dofs()[1]:
            QMessageBox.warning(self, "Couplage", "Choisir deux mouvements différents.")
            return
        if abs(self.k.value()) < 1e-12:
            QMessageBox.warning(self, "Couplage", "Le rapport k ne peut pas être nul.")
            return
        self.accept()

    def coupling(self):
        from ..model import Coupling
        a, b = self.dofs()
        return Coupling(self.name.text().strip() or "Couplage", self.cb["in"][0].currentData(), a,
                        self.cb["out"][0].currentData(), b, self.k.value())


class FrameDialog(QDialog):
    """Changement du repère général (ordre et sens des axes)."""
    AX = [("+x", (1, 0, 0)), ("−x", (-1, 0, 0)), ("+y", (0, 1, 0)), ("−y", (0, -1, 0)), ("+z", (0, 0, 1)),
          ("−z", (0, 0, -1))]
    PRESETS = [("Personnalisé", None),
               ("Le modèle a Y vers le haut → Z vers le haut", ("+x", "−z", "+y")),
               ("Le modèle a X vers le haut → Z vers le haut", ("+y", "+z", "+x")),
               ("Le modèle a Z vers le bas → Z vers le haut", ("+x", "−y", "−z")),
               ("Permutation circulaire x → y → z", ("+z", "+x", "+y"))]

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Repère général")
        f = QFormLayout(self)
        t = QLabel("Choisir, pour chaque nouvel axe, l'ancien axe qui lui correspond. Tout le modèle (pièces, "
                   "liaisons, efforts) est tourné : seule l'orientation des axes change. La pesanteur garde sa "
                   "définition dans le nouveau repère (par défaut selon −Z).")
        t.setWordWrap(True)
        f.addRow(t)
        self.pre = QComboBox()
        for lab, _ in self.PRESETS:
            self.pre.addItem(lab)
        self.pre.currentIndexChanged.connect(self._preset)
        f.addRow("Cas courant", self.pre)
        self.c = []
        for i, n in enumerate("XYZ"):
            c = QComboBox()
            for lab, _ in self.AX:
                c.addItem(lab)
            c.setCurrentIndex(2 * i)
            c.currentIndexChanged.connect(self._check)
            f.addRow(f"Nouvel axe {n} = ancien", c)
            self.c.append(c)
        self.msg = QLabel()
        self.msg.setWordWrap(True)
        f.addRow(self.msg)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        self.okb = bb.button(QDialogButtonBox.Ok)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        f.addRow(bb)
        self._check()

    def _preset(self, i):
        p = self.PRESETS[i][1]
        if p:
            labs = [a for a, _ in self.AX]
            for c, a in zip(self.c, p):
                c.blockSignals(True)
                c.setCurrentIndex(labs.index(a))
                c.blockSignals(False)
            self._check()

    def matrix(self):
        return np.array([self.AX[c.currentIndex()][1] for c in self.c], float)

    def _check(self, *_):
        P = self.matrix()
        d = np.linalg.det(P)
        if abs(abs(d) - 1) > 1e-9:
            self.msg.setText("<span style='color:#b00020'>Chaque ancien axe doit être utilisé une seule fois.</span>")
            self.okb.setEnabled(False)
        elif d < 0:
            self.msg.setText("<span style='color:#b00020'>Repère indirect : changer le sens d'un axe.</span>")
            self.okb.setEnabled(False)
        else:
            self.msg.setText("<span style='color:#1a7f37'>Repère direct : changement possible.</span>")
            self.okb.setEnabled(True)


class JointPositionDialog(QDialog):
    """Place une liaison à une valeur donnée ; le mécanisme s'assemble autour."""
    ROT = ("pivot", "pivot_glissant", "helicoidale", "appui_plan", "rotule_doigt")
    TR = ("glissiere", "pivot_glissant", "helicoidale")

    def __init__(self, mech, current, parent=None):
        """current(k, dof) -> valeur actuelle en SI."""
        super().__init__(parent)
        self.setWindowTitle("Positionner une liaison")
        self.mech, self.current = mech, current
        f = QFormLayout(self)
        t = QLabel("La liaison choisie est amenée à la valeur demandée ; les autres pièces suivent en respectant "
                   "toutes les liaisons (les moteurs sont ignorés). La position obtenue devient la position de "
                   "départ. Valeurs mesurées depuis la position où la liaison a été créée.")
        t.setWordWrap(True)
        f.addRow(t)
        self.j = QComboBox()
        for k, jt in enumerate(mech.joints):
            if jt.jtype in self.ROT + self.TR:
                self.j.addItem(f"{jt.name} ({jt.type_label})", k)
        self.d = QComboBox()
        f.addRow("Liaison", self.j)
        f.addRow("Mouvement", self.d)
        self.cur = QLabel()
        f.addRow("Valeur actuelle", self.cur)
        self.val = _spin(-1e6, 1e6, 0.0, 3)
        f.addRow("Nouvelle valeur", self.val)
        self.msg = QLabel()
        self.msg.setWordWrap(True)
        f.addRow(self.msg)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.button(QDialogButtonBox.Ok).setText("Positionner")
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        f.addRow(bb)
        self.j.currentIndexChanged.connect(self._dofs)
        self.d.currentIndexChanged.connect(self._cur)
        self._dofs()

    def _dofs(self, *_):
        self.d.blockSignals(True)
        self.d.clear()
        k = self.j.currentData()
        if k is not None:
            t = self.mech.joints[k].jtype
            if t in self.ROT:
                self.d.addItem("rotation autour de z", "rotation")
            if t in self.TR:
                self.d.addItem("translation selon z", "translation")
        self.d.blockSignals(False)
        self._cur()

    def _cur(self, *_):
        k, dof = self.j.currentData(), self.d.currentData()
        if k is None or dof is None:
            return
        v = self.current(k, dof)
        if dof == "rotation":
            self.val.setSuffix(" °")
            self.cur.setText(f"{np.degrees(v):.3f} °")
            self.val.setValue(np.degrees(v))
        else:
            self.val.setSuffix(" mm")
            self.cur.setText(f"{v * 1e3:.3f} mm")
            self.val.setValue(v * 1e3)

    def target(self):
        k, dof = self.j.currentData(), self.d.currentData()
        v = self.val.value()
        return k, dof, (np.radians(v) if dof == "rotation" else v * 1e-3)
