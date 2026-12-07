@echo off
rem Four-layer controller with the ILOS brain, no window (about 7-15 min). Usage: w5_wsl_ilos.bat [task]
cd /d "%~dp0.."
set "TASK=%~1"
if "%TASK%"=="" set "TASK=goal_left"
wsl.exe --cd "%CD%" -- bash wsl/run.sh ilos %TASK%
start "" "%CD%\sofa_snake\hrl\results\ilos_%TASK%.png"
pause
