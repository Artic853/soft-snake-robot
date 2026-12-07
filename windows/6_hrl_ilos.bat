@echo off
rem Classical four-layer run without a window: CPG spine + capacitive PI loop + ILOS brain.
rem Usage: 6_hrl_ilos.bat [task]   tasks: goal_left (default), goal_right, band_L4, band_L2
rem About 7-15 minutes per task. Saves sofa_snake\hrl\results\ilos_<task>.png
call "%~dp0env.bat"
set "TASK=%~1"
if "%TASK%"=="" set "TASK=goal_left"
cd /d "%HERE%\sofa_snake\hrl"
"%PY%" run_ilos.py %TASK% %2 %3 %4
start "" "%HERE%\sofa_snake\hrl\results\ilos_%TASK%.png"
pause
