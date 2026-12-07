@echo off
rem Opens the SOFA window with the four-layer controller driving the snake to a goal.
rem Usage: 7_hrl_gui.bat [task] [policy.pt]
rem   7_hrl_gui.bat                         ILOS brain, task goal_left
rem   7_hrl_gui.bat band_L2                 ILOS brain, polished band
rem   7_hrl_gui.bat goal_left runs\ppoc\best.pt    trained PPOC brain
rem Press Animate. The console window prints the brain's commands.
call "%~dp0env.bat"
cd /d "%HERE%\sofa_snake\hrl"
set "HRL_TASK=%~1"
if "%HRL_TASK%"=="" set "HRL_TASK=goal_left"
set "HRL_POLICY=%~2"
"%SOFA_ROOT%\bin\runSofa.exe" -l SofaPython3 hier_scene.py
if errorlevel 1 pause
