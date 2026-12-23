"""Lancement : python -m mecasim [projet.mecasim | fichier.step]"""
import os
import sys


def app_dir():
    """Dossier de l'application : celui de l'exécutable (version .exe) ou du projet (version Python)."""
    if getattr(sys, "frozen", False):
        return os.path.dirname(sys.executable)
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def autotest():
    """Vérifie l'installation sans interface : python -m mecasim --autotest  (ou MecaSim.exe --autotest).
    Résultat écrit dans mecasim_autotest.txt à côté de l'application."""
    import traceback
    out = os.path.join(app_dir(), "mecasim_autotest.txt")
    lines = []
    try:
        import numpy as np
        from .model import Mechanism
        from .cad import load_step
        from .solver import Solver
        from .results import compute
        proj = os.path.join(app_dir(), "exemples", "barriere.mecasim")
        m = Mechanism.load(proj, load_step)
        lines.append(f"Import STEP : {len(m.bodies)} pièces, masses " +
                     ", ".join(f"{b.name} {b.mass:.2f} kg" for b in m.bodies))
        s = Solver(m)
        a = s.analyse()
        lines.append(f"Mobilité m = {a['m']}, hyperstatisme h = {a['h']}")
        tr = s.simulate(4.0, 100)
        r = compute(m, tr, True)
        C = r.series["mPivot support/lisseeff"].data
        lines.append(f"Couple moteur max = {np.max(np.abs(C)):.2f} N·m (attendu 275,5)")
        ok = abs(np.max(np.abs(C)) - 275.5) < 1.0
        lines.append("RÉSULTAT : OK" if ok else "RÉSULTAT : ÉCART ANORMAL")
    except Exception:
        lines.append("RÉSULTAT : ERREUR\n" + traceback.format_exc())
        ok = False
    try:
        with open(out, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
    except OSError:
        pass
    print("\n".join(lines))
    sys.exit(0 if ok else 1)


def main():
    if "--autotest" in sys.argv:
        autotest()
    os.environ.setdefault("QT_API", "pyside6")
    if sys.platform == "win32":    # icône propre dans la barre des tâches (au lieu de celle de Python)
        try:
            import ctypes
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("FBoudie.MecaSim")
        except Exception:
            pass
    from PySide6.QtWidgets import QApplication
    from PySide6.QtGui import QIcon
    from .gui.main_window import MainWindow

    app = QApplication(sys.argv)
    try:   # boutons standard (OK, Annuler, Fermer…) en français
        from PySide6.QtCore import QTranslator, QLibraryInfo, QLocale
        tr = QTranslator(app)
        if tr.load(QLocale(QLocale.French), "qtbase", "_", QLibraryInfo.path(QLibraryInfo.TranslationsPath)):
            app.installTranslator(tr)
    except Exception:
        pass
    app.setApplicationName("MecaSim")
    app.setStyle("Fusion")
    res = os.path.join(os.path.dirname(os.path.abspath(__file__)), "resources")
    icon = QIcon()
    for name in ("icone.ico", "icone.png"):
        if os.path.exists(os.path.join(res, name)):
            icon.addFile(os.path.join(res, name))
    app.setWindowIcon(icon)
    w = MainWindow()
    w.show()
    if len(sys.argv) > 1:
        arg = sys.argv[1]
        if arg.lower().endswith((".mecasim", ".json")):
            w.load_project(arg)
        else:
            from .cad import load_step
            w.mech.add_step(arg, load_step(arg))
            w.viewer.set_mechanism(w.mech)
            w.refresh_tree()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
