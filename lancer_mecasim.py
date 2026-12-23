"""Fichier principal de MecaSim : python lancer_mecasim.py  (ou double-clic).
C'est aussi le point d'entrée de la version exécutable (MecaSim.exe)."""
import os
import sys
import traceback

if not getattr(sys, "frozen", False):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def erreur(msg):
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
        from mecasim.__main__ import main
        main()
    except SystemExit:
        raise
    except Exception:
        erreur(traceback.format_exc())
