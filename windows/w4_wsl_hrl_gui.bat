@echo off
rem SOFA window with the four-layer controller. Usage: w4_wsl_hrl_gui.bat [task] [policy]
rem   tasks: goal_left (default), goal_right, band_L4, band_L2
rem   policy: a trained brain, e.g. runs/ppoc/best.pt (default: the ILOS brain)
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh hrl_gui %1 %2
if errorlevel 1 pause
