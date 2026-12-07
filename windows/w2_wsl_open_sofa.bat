@echo off
rem SOFA window with the snake on the low-friction floor where it crawls. Press Animate.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa
if errorlevel 1 pause
