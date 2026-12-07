@echo off
rem SOFA window with Rev E and the steadier camera head (quieter head module): about 10 % slower,
rem a fifth less camera swing (IMPROVED.md, round 2).
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa_reve reve_steady
if errorlevel 1 pause
