@echo off
rem Fit the model to your bench measurements in sofa_snake\ident\data (see sofa_snake\ident\README.md),
rem then open SOFA with the fitted values.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh fit
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa_measured
pause
