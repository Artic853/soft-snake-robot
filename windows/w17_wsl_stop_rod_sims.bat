@echo off
rem Stops any PyElastica / Py-DiSMech run that is still going.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh rods_stop
timeout /t 3 >nul
