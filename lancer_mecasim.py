"""Fichier principal de MecaSim : python lancer_mecasim.py  (ou double-clic).
C'est aussi le point d'entrée de la version exécutable (MecaSim.exe)."""
import os
import sys
import traceback

if not getattr(sys, "frozen", False):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def ouvrir_journal():
    """Version .exe (sans console) : messages et plantages de bas niveau écrits dans
    mecasim_journal.txt, à côté de MecaSim.exe (ou dans le dossier temporaire)."""
    if not getattr(sys, "frozen", False):
        return None
    import faulthandler
    import tempfile
    import time
    f = None
    for base in (os.path.dirname(sys.executable), tempfile.gettempdir()):
        try:
            f = open(os.path.join(base, "mecasim_journal.txt"), "w", encoding="utf-8", buffering=1)
            break
        except OSError:
            f = None
    if f is None:
        return None
    if sys.stdout is None:
        sys.stdout = f
    if sys.stderr is None:
        sys.stderr = f
    faulthandler.enable(file=f, all_threads=True)
    f.write("MecaSim - démarrage " + time.strftime("%Y-%m-%d %H:%M:%S") + "\n")
    f.write("exe : " + sys.executable + "\nPython " + sys.version + "\n")
    return f


JOURNAL = ouvrir_journal()



def chemins_dll():
    """Version .exe sous Windows : indique explicitement où se trouvent les DLL de Qt, VTK et OpenCASCADE."""
    if not (getattr(sys, "frozen", False) and sys.platform == "win32"):
        return
    base = getattr(sys, "_MEIPASS", os.path.dirname(sys.executable))
    for sub in ("", "PySide6", "shiboken6", "cadquery_ocp.libs", "OCP", "vtkmodules", "vtk.libs"):
        d = os.path.join(base, sub)
        if os.path.isdir(d):
            try:
                os.add_dll_directory(d)
            except OSError:
                pass
            os.environ["PATH"] = d + os.pathsep + os.environ.get("PATH", "")


chemins_dll()


def log(msg):
    if JOURNAL is not None:
        JOURNAL.write(msg + "\n")


def erreur(msg):
    log("ERREUR :\n" + msg)
    """Affiche l'erreur de démarrage, même sans console (version .exe) ; copie dans mecasim_erreur.txt."""
    base = os.path.dirname(sys.executable if getattr(sys, "frozen", False) else os.path.abspath(__file__))
    try:
        with open(os.path.join(base, "mecasim_erreur.txt"), "w", encoding="utf-8") as f:
            f.write(msg)
    except OSError:
        pass
    try:
        from PySide6.QtWidgets import QApplication, QMessageBox
        app = QApplication.instance() or QApplication(sys.argv)
        QMessageBox.critical(None, "MecaSim", "Erreur au démarrage :\n\n" + msg[-1500:])
        return
    except Exception:
        pass
    print(msg)
    if sys.stdin is not None and not getattr(sys, "frozen", False):
        print("\nLes dépendances sont-elles installées ?  python -m pip install -r requirements.txt")
        input("Appuyer sur Entrée pour fermer...")


if __name__ == "__main__":
    try:
        log("import de MecaSim...")
        from mecasim.__main__ import main
        main(log)
    except SystemExit:
        raise
    except Exception:
        erreur(traceback.format_exc())
