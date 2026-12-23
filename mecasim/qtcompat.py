"""Compatibilité Qt 6 (PySide6) / Qt 5 (PyQt5).

Qt 6 demande Windows 10 version 1809 ou plus récent ; Qt 5.15 fonctionne jusqu'à Windows 7.
MecaSim utilise PySide6 s'il est installé, sinon PyQt5 (QT_API peut forcer le choix).
Ce module doit être importé avant qtpy, pyvistaqt et matplotlib.
"""
import importlib.util
import os

if not os.environ.get("QT_API"):
    for _api, _mod in (("pyside6", "PySide6"), ("pyqt5", "PyQt5")):
        if importlib.util.find_spec(_mod) is not None:
            os.environ["QT_API"] = _api
            break

from qtpy import QtCore, QtGui, QtWidgets, API_NAME  # noqa: E402,F401

QT5 = QtCore.qVersion().startswith("5.")


def pos(ev):
    """Position d'un événement souris (QPointF), Qt 5 ou Qt 6."""
    return ev.position() if hasattr(ev, "position") else ev.localPos()


def set_row_visible(form, widget, visible):
    """QFormLayout.setRowVisible (Qt ≥ 6.4), avec repli pour Qt 5."""
    if hasattr(form, "setRowVisible"):
        form.setRowVisible(widget, visible)
        return
    widget.setVisible(visible)
    lab = form.labelForField(widget)
    if lab is not None:
        lab.setVisible(visible)


def translations_dir():
    info = QtCore.QLibraryInfo
    if hasattr(info, "path"):
        return info.path(info.TranslationsPath)
    return info.location(info.TranslationsPath)
