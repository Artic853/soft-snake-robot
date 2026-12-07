@echo off
rem One-time: installs SOFA v24.06 (Linux) + Python 3.10 + PyTorch + Gymnasium inside WSL Ubuntu.
rem Read w0_install_wsl.txt first. Ubuntu will ask for your Ubuntu password once.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/setup.sh --hrl
if errorlevel 1 ( echo. & echo Setup did not finish. Is WSL installed? See w0_install_wsl.txt. )
pause
