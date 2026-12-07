@echo off
rem Every design in PyElastica and Py-DiSMech, compared with SOFA (about 10 minutes); opens the chart.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh rods_compare
if errorlevel 1 pause
