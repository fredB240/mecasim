@echo off
rem 3. Ouvre auto-py-to-exe avec la configuration de MecaSim deja chargee
cd /d "%~dp0"
set PYTHONUTF8=1
chcp 65001 >nul
call .venv\Scripts\activate.bat
if not exist auto-py-to-exe-config.json (echo Lancer d abord 2_preparer_configuration.bat & pause & exit /b 1)
python -m auto_py_to_exe -c auto-py-to-exe-config.json -o "%~dp0sortie_exe" -lang fr
