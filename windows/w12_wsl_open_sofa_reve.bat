@echo off
rem SOFA window with Rev E: heavier (81 g, camera head, converter, battery, switch boards on flex PCB),
rem 60-layer films, faster gait (sofa_snake\design\REV_E.md). About 15x slower than real time.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa_reve
if errorlevel 1 pause
