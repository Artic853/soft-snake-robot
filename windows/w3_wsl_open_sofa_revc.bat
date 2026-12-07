@echo off
rem SOFA window with Rev C exactly as designed (friction locks it; see sofa_snake\GUIDE.md section 6).
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh sofa_revc
if errorlevel 1 pause
