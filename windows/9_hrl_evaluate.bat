@echo off
rem Runs a trained brain on a task and plots it like the ILOS baseline.
rem Usage: 9_hrl_evaluate.bat [run name] [task]     e.g. 9_hrl_evaluate.bat ppoc band_L2
call "%~dp0env.bat"
set "N=%~1" & set "TASK=%~2"
if "%N%"=="" set "N=ppoc"
if "%TASK%"=="" set "TASK=goal_left"
cd /d "%HERE%\sofa_snake\hrl"
"%PY%" evaluate.py runs\%N%\best.pt %TASK%
start "" "%HERE%\sofa_snake\hrl\results\ppoc_%TASK%_%N%.png"
pause
