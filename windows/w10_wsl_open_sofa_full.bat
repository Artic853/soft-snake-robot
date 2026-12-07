@echo off
rem SOFA window with the full model: strips as a real film layer, rocks through SOFA's contact,
rem HV driver with leakage and breakdown, battery and converter on board (sofa_snake\design\FULL_MODEL.md).
rem It runs about 15x slower than real time.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa_full
if errorlevel 1 pause
