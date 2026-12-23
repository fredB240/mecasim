"""Compilation de MecaSim en application Windows (PyInstaller).

À lancer depuis le dossier de MecaSim, avec le Python où les dépendances sont installées
(le plus simple : double-cliquer sur compiler_exe.bat, qui fait tout) :

    python build_exe.py              → dossier dist/MecaSim/ contenant MecaSim.exe (recommandé)
    python build_exe.py --onefile    → un seul fichier dist/MecaSim.exe (démarrage plus lent)
    python build_exe.py --config     → crée auto-py-to-exe-config.json, à importer dans auto-py-to-exe

Pourquoi un dossier plutôt qu'un seul fichier ? MecaSim embarque OpenCASCADE, VTK et Qt (environ 1 Go).
Un « onefile » doit tout décompresser à chaque lancement (30 s à 1 min) ; la version dossier démarre
en quelques secondes. Pour la distribuer, zippez le dossier dist/MecaSim.

Après compilation, vérifiez l'exécutable : MecaSim.exe --autotest  → fichier mecasim_autotest.txt.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

# console Windows (cp850 / cp1252) : ne jamais planter sur un caractère non affichable
for _f in (sys.stdout, sys.stderr):
    try:
        _f.reconfigure(errors="replace")
    except Exception:
        pass

HERE = Path(__file__).resolve().parent
# Qt 6 (PySide6, Windows 10 1809 et plus récent) ou Qt 5 (PyQt5, Windows 7 à Windows 10 1607…)
QT = os.environ.get("MECASIM_QT", "pyside6").lower()
if QT not in ("pyside6", "pyqt5"):
    sys.exit("MECASIM_QT doit valoir pyside6 ou pyqt5")
NAME = "MecaSim"
SCRIPT = HERE / "lancer_mecasim.py"
ICON = HERE / "mecasim" / "resources" / "icone.ico"


def site_dir(module: str) -> Path:
    mod = __import__(module)
    return Path(mod.__file__).resolve().parent


def check_deps():
    missing = []
    for m in ("OCP", "PySide6" if QT == "pyside6" else "PyQt5", "qtpy", "pyvista", "pyvistaqt", "vtkmodules",
              "matplotlib", "numpy"):
        try:
            __import__(m)
        except ImportError:
            missing.append(m)
    if missing:
        sys.exit("Modules manquants dans ce Python : " + ", ".join(missing) +
                 "\n-> python -m pip install -r requirements.txt")
    try:
        import PyInstaller  # noqa: F401
    except ImportError:
        sys.exit("PyInstaller n'est pas installé : python -m pip install pyinstaller")


def ocp_libs() -> list[Path]:
    """Bibliothèques natives d'OpenCASCADE livrées à côté du paquet (cadquery_ocp.libs, OCP.libs…)."""
    root = site_dir("OCP").parent
    return [p for p in root.iterdir() if p.is_dir() and p.name.endswith(".libs")
            and ("ocp" in p.name.lower() or "cadquery" in p.name.lower())]


def pyinstaller_args(onefile: bool) -> list[str]:
    sep = os.pathsep
    args = ["--noconfirm", "--clean", "--windowed", "--onefile" if onefile else "--onedir",
            "--name", NAME, "--icon", str(ICON),
            # OpenCASCADE : module compilé + petits paquets « proxy » (OCP.TopoDS, OCP.gp…)
            "--collect-submodules", "OCP", "--collect-binaries", "OCP",
            # 3D et courbes
            "--collect-data", "pyvista", "--collect-submodules", "pyvistaqt",
            "--hidden-import", "matplotlib.backends.backend_qtagg", "--hidden-import", "qtpy",
            "--hidden-import", "vtkmodules.all",
            # ressources de l'application (icône)
            "--add-data", f"{HERE / 'mecasim' / 'resources'}{sep}mecasim/resources",
            # bibliothèques inutiles qui alourdiraient l'exécutable
            "--exclude-module", "tkinter", "--exclude-module", "PyQt6", "--exclude-module", "PySide2", "--exclude-module", "IPython", "--exclude-module", "jupyter",
            "--exclude-module", "trame", "--exclude-module", "pytest",
            "--exclude-module", "mypy", "--exclude-module", "gi"]
    if os.name == "nt":                             # runtime Visual C++ embarqué (postes sans vc_redist)
        sys32 = Path(os.environ.get("SystemRoot", r"C:\Windows")) / "System32"
        for n in ("msvcp140.dll", "msvcp140_1.dll", "msvcp140_2.dll", "msvcp140_atomic_wait.dll",
                  "vcruntime140.dll", "vcruntime140_1.dll", "concrt140.dll"):
            if (sys32 / n).exists():
                args += ["--add-binary", f"{sys32 / n}{sep}."]
    if QT == "pyside6":                             # une seule version de Qt dans l'exécutable
        args += ["--exclude-module", "PyQt5"]
    else:
        args += ["--exclude-module", "PySide6", "--exclude-module", "shiboken6",
                 "--hidden-import", "PyQt5.QtSvg", "--hidden-import", "PyQt5.sip"]
    for libs in ocp_libs():                         # DLL d'OpenCASCADE (ou .so sous Linux)
        args += ["--add-binary", f"{libs}{sep}{libs.name}"]
    args.append(str(SCRIPT))
    return args


def copy_extras(dest: Path):
    """Exemples et mode d'emploi à côté de l'exécutable (modifiables par l'utilisateur)."""
    ex = dest / "exemples"
    ex.mkdir(parents=True, exist_ok=True)
    for f in (HERE / "exemples").iterdir():
        if f.suffix.lower() in (".step", ".stp", ".mecasim"):
            shutil.copy2(f, ex / f.name)
    for f in ("LISEZMOI.md",):
        if (HERE / f).exists():
            shutil.copy2(HERE / f, dest / f)


def build(onefile: bool):
    check_deps()
    cmd = [sys.executable, "-m", "PyInstaller"] + pyinstaller_args(onefile)
    print("Commande PyInstaller :\n  " + " ".join(f'"{c}"' if " " in c else c for c in cmd) + "\n")
    subprocess.run(cmd, cwd=HERE, check=True)
    dest = HERE / "dist" if onefile else HERE / "dist" / NAME
    copy_extras(dest)
    exe = dest / (NAME + (".exe" if os.name == "nt" else ""))
    print(f"\nOK - Terminé : {exe}")
    print("  Vérification : lancer  " + f'"{exe}" --autotest' + "  puis lire mecasim_autotest.txt")
    if not onefile:
        print(f"  Pour distribuer : zipper le dossier {dest}")


def write_config(onefile: bool):
    args = pyinstaller_args(onefile)
    opts = [{"optionDest": "noconfirm", "value": True}, {"optionDest": "filenames", "value": args[-1]},
            {"optionDest": "onefile", "value": onefile}, {"optionDest": "console", "value": False},
            {"optionDest": "icon_file", "value": str(ICON)}, {"optionDest": "name", "value": NAME},
            {"optionDest": "clean_build", "value": True}]
    pairs = {"--contents-directory": "contents_directory", "--collect-submodules": "collect_submodules", "--collect-binaries": "collect_binaries",
             "--collect-data": "collect_data", "--hidden-import": "hiddenimports", "--add-data": "datas",
             "--add-binary": "binaries", "--exclude-module": "excludes"}
    for i, a in enumerate(args):
        if a in pairs:
            opts.append({"optionDest": pairs[a], "value": args[i + 1]})
    cfg = {"version": "auto-py-to-exe-configuration_v1", "pyinstallerOptions": opts,
           "nonPyinstallerOptions": {"increaseRecursionLimit": True, "manualArguments": "",
                                     "outputDirectory": str(HERE / "sortie_exe")}}
    path = HERE / "auto-py-to-exe-config.json"
    path.write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"OK - Configuration créée : {path}")
    print("  Dans auto-py-to-exe : Paramètres > « Importer la configuration depuis un fichier JSON ».")
    print("  Ou directement : python -m auto_py_to_exe -c auto-py-to-exe-config.json")
    print("  Après conversion, copiez le dossier exemples à côté de MecaSim.exe.")


if __name__ == "__main__":
    onefile = "--onefile" in sys.argv
    if "--config" in sys.argv:
        check_deps()
        write_config(onefile)
    else:
        build(onefile)
