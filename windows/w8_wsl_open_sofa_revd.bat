@echo off
rem SOFA window with Rev D, the improved design: 40-layer films running the full body length, scaled belly, 0.25 Hz.
rem It crawls on a floor with 3x more sideways grip than the demo floor (see sofa_snake\design\DESIGN_STUDY.md).
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa_revd
if errorlevel 1 pause
