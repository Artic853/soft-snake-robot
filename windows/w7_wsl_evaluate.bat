@echo off
rem Runs a trained brain on a task. Usage: w7_wsl_evaluate.bat [name] [task]
cd /d "%~dp0.."
set "N=%~1" & set "TASK=%~2"
if "%N%"=="" set "N=ppoc"
if "%TASK%"=="" set "TASK=goal_left"
wsl.exe --cd "%CD%" -- bash wsl/run.sh evaluate %N% %TASK%
start "" "%CD%\sofa_snake\hrl\results\ppoc_%TASK%_%N%.png"
pause
