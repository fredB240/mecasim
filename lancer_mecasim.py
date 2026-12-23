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
    for sub in ("", "PySide6", "shiboken6", os.path.join("PyQt5", "Qt5", "bin"), "cadquery_ocp.libs", "OCP",
                "vtkmodules", "vtk.libs"):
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


def diagnostic_dll():
    """Après un « DLL load failed » : indique quelles bibliothèques Windows ne se chargent pas."""
    if sys.platform != "win32":
        return ""
    import ctypes
    import platform
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    lignes = ["", "--- Diagnostic des bibliothèques ---",
              "Windows " + platform.version() + " (" + platform.machine() + ")"]
    systeme = ["msvcp140.dll", "msvcp140_1.dll", "msvcp140_2.dll", "vcruntime140.dll", "vcruntime140_1.dll",
               "ucrtbase.dll", "d3d11.dll", "dxgi.dll", "opengl32.dll"]
    for nom in systeme:
        try:
            ctypes.WinDLL(nom)
            lignes.append("OK        " + nom)
        except OSError:
            lignes.append("MANQUANTE " + nom)
    for rel in (r"PySide6\Qt6Core.dll", r"shiboken6\shiboken6.abi3.dll", r"PySide6\pyside6.abi3.dll",
                r"PySide6\Qt6Gui.dll", r"PySide6\Qt6Widgets.dll", r"PyQt5\Qt5\bin\Qt5Core.dll",
                r"PyQt5\Qt5\bin\Qt5Gui.dll", r"PyQt5\Qt5\bin\Qt5Widgets.dll"):
        chemin = os.path.join(base, rel)
        if not os.path.exists(chemin):
            if not os.path.isdir(os.path.dirname(chemin)):
                continue
            lignes.append("ABSENTE   " + rel + "  (fichier supprimé par l'antivirus ?)")
            continue
        try:
            ctypes.WinDLL(chemin)
            lignes.append("OK        " + rel)
        except OSError as e:
            lignes.append("ÉCHEC     " + rel + " : " + str(e))
    try:
        build = sys.getwindowsversion().build
    except Exception:
        build = 99999
    if build < 17763 and any("Qt6" in l and l.startswith("ÉCHEC") for l in lignes):
        lignes.append("=> Windows 10 antérieur à la version 1809 : Qt 6 ne peut pas fonctionner. "
                      "Utiliser la version de MecaSim pour Windows ancien (Qt 5), zip « MecaSim-Windows-ancien ».")
    if any(l.startswith("MANQUANTE msvcp") or l.startswith("MANQUANTE vcruntime") for l in lignes):
        lignes.append("=> Installer le runtime Microsoft Visual C++ 2015-2022 (x64) : "
                      "https://aka.ms/vs/17/release/vc_redist.x64.exe")
    return "\n".join(lignes)


def erreur(msg):
    if "DLL load failed" in msg:
        try:
            msg += "\n" + diagnostic_dll()
        except Exception as e:
            msg += "\n(diagnostic impossible : " + str(e) + ")"
    log("ERREUR :\n" + msg)
    """Affiche l'erreur de démarrage, même sans console (version .exe) ; copie dans mecasim_erreur.txt."""
    base = os.path.dirname(sys.executable if getattr(sys, "frozen", False) else os.path.abspath(__file__))
    try:
        with open(os.path.join(base, "mecasim_erreur.txt"), "w", encoding="utf-8") as f:
            f.write(msg)
    except OSError:
        pass
    try:
        import mecasim.qtcompat  # noqa: F401
        from qtpy.QtWidgets import QApplication, QMessageBox
        app = QApplication.instance() or QApplication(sys.argv)
        QMessageBox.critical(None, "MecaSim", "Erreur au démarrage :\n\n" + msg[-2500:])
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
