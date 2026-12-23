@echo off
rem 2. Cree auto-py-to-exe-config.json avec les chemins de CE PC (a refaire si le dossier est deplace)
cd /d "%~dp0"
set PYTHONUTF8=1
chcp 65001 >nul
call .venv\Scripts\activate.bat
python build_exe.py --config
if errorlevel 1 (echo. & echo ECHEC : lancer d abord 1_installer.bat) else (echo. & echo Etape suivante : 3_ouvrir_auto-py-to-exe.bat)
pause
