# Créer MecaSim.exe avec auto-py-to-exe

Ce dossier contient tout ce qu'il faut. Le script d'entrée est **`lancer_mecasim.py`**, à côté du dossier `mecasim`.

## En 4 étapes

| Étape | Fichier | Rôle |
|---|---|---|
| 1 | `1_installer.bat` | Crée `.venv` et installe MecaSim, PyInstaller et auto-py-to-exe (environ 1,5 Go téléchargés). Python 3.10 à 3.13 est requis ; 3.12 est conseillé. |
| 2 | `2_preparer_configuration.bat` | Crée `auto-py-to-exe-config.json` avec les chemins de **ce PC** (bibliothèques OpenCASCADE, icône, exemples). Refaites cette étape si vous déplacez le dossier. |
| 3 | `3_ouvrir_auto-py-to-exe.bat` | Ouvre auto-py-to-exe avec la configuration déjà chargée. Cliquez sur **CONVERTIR .PY EN .EXE** et attendez 5 à 15 minutes. |
| 4 | `4_verifier_exe.bat` | Lance `MecaSim.exe --autotest`. Le résultat doit se terminer par « RÉSULTAT : OK ». |

Le résultat se trouve dans **`sortie_exe\MecaSim\`** : `MecaSim.exe` et ses bibliothèques, dans le sous-dossier `_internal`. **Copiez le dossier `exemples` à côté de `MecaSim.exe`.** Pour distribuer l'application, zippez ce dossier. Les postes élèves n'ont alors besoin ni de Python ni d'aucune installation.

Si vous ouvrez auto-py-to-exe vous-même, utilisez **Paramètres ▸ Importer la configuration depuis un fichier JSON** et choisissez `auto-py-to-exe-config.json`. Attention : auto-py-to-exe doit être lancé avec le Python de `.venv`, celui où MecaSim est installé ; sinon les modules ne sont pas trouvés.

## Ce que la configuration règle (pour vérifier dans auto-py-to-exe)

| Section d'auto-py-to-exe | Valeur |
|---|---|
| Script Location | `lancer_mecasim.py` |
| Onefile | **One Directory**, plus rapide au lancement ; One File se décompresse à chaque démarrage (30 s à 1 min). |
| Console Window | **Window Based**, sans console |
| Icon | `mecasim\resources\icone.ico` |
| Additional Files | `mecasim\resources` vers `mecasim/resources` |
| Advanced ▸ --name | `MecaSim` |
| Advanced ▸ --collect-submodules | `OCP`, `pyvistaqt` |
| Advanced ▸ --collect-binaries | `OCP` |
| Advanced ▸ --collect-data | `pyvista` |
| Advanced ▸ --hidden-import | `matplotlib.backends.backend_qtagg`, `vtkmodules.all` |
| Advanced ▸ --add-binary | le dossier `cadquery_ocp.libs` (DLL d'OpenCASCADE), trouvé automatiquement |
| Advanced ▸ --exclude-module | `tkinter`, `PyQt5`, `PyQt6`, `PySide2`, `IPython`, `jupyter`, `trame`, `pytest`, `mypy`, `gi` |
| Settings ▸ Output directory | `sortie_exe` |

Deux réglages sont indispensables : `--collect-submodules OCP`, sans lequel l'import des fichiers STEP échoue, et `--exclude-module mypy`, sans lequel la vue 3D peut planter au démarrage.

## En cas de problème

- **L'exécutable ne démarre pas :** le message d'erreur s'affiche et il est copié dans `mecasim_erreur.txt`. Le déroulement du démarrage est noté dans `mecasim_journal.txt`. Les deux fichiers sont à côté de `MecaSim.exe`.
- **Vérifier l'interface :** `MecaSim.exe --test-gui` écrit `mecasim_test_gui.txt`, qui doit se terminer par « RÉSULTAT GUI : OK ».
- **« Module introuvable » pendant la conversion :** auto-py-to-exe n'a pas été lancé avec le Python de `.venv`. Utilisez `3_ouvrir_auto-py-to-exe.bat`.
- **L'antivirus bloque ou supprime l'exe :** c'est fréquent avec PyInstaller. Ajoutez une exception pour le dossier `sortie_exe`.
- **Sans auto-py-to-exe :** `python build_exe.py` fait la même conversion en ligne de commande, avec un résultat dans `dist\MecaSim`.
