@echo off
rem Health checks of all three simulators (about 5 min): stiction, a short crawl, agreement.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh checks
pause
