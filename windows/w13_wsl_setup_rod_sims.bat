@echo off
rem Installs PyElastica and Py-DiSMech inside WSL (once; needs internet). See rodsim\README.md.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh rods_setup
pause
