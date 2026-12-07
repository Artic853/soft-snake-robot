@echo off
rem Rev E in Py-DiSMech (discrete elastic rod), 12 s; opens the animation when done (about two minutes).
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh dismech reve 12
if errorlevel 1 pause
