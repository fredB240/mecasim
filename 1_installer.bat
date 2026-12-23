@echo off
rem 1. Installe Python, les modules de MecaSim, PyInstaller et auto-py-to-exe dans .venv
cd /d "%~dp0"
set PYTHONUTF8=1
chcp 65001 >nul
if exist .venv goto install
for %%V in (3.12 3.13 3.11 3.10) do (
  py -%%V -c "import sys" >nul 2>&1 && (py -%%V -m venv .venv & goto install)
)
python -m venv .venv
:install
call .venv\Scripts\activate.bat
python --version
python -m pip install --upgrade pip
python -m pip install -r requirements_exe.txt
if errorlevel 1 (echo. & echo ECHEC de l installation : voir les messages ci-dessus.) else (echo. & echo Installation terminee. Etape suivante : 2_preparer_configuration.bat)
pause
