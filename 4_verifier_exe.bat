@echo off
rem 4. Verifie l executable produit (fichier mecasim_autotest.txt)
cd /d "%~dp0"
set PYTHONUTF8=1
chcp 65001 >nul
if not exist sortie_exe\MecaSim\MecaSim.exe (echo MecaSim.exe introuvable dans sortie_exe\MecaSim & pause & exit /b 1)
sortie_exe\MecaSim\MecaSim.exe --autotest
type sortie_exe\MecaSim\mecasim_autotest.txt
pause
