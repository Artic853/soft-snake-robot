@echo off
rem SOFA window with Rev D in a realistic setting: real 40-layer films, an HV driver limited
rem to 200 uA, a floor with 0.2 mm bumps and 1 mN of tether drag (see sofa_snake\design\REALISM.md).
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa_real
if errorlevel 1 pause
