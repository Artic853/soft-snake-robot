@echo off
rem ONE-TIME: installs WSL (Linux inside Windows) with Ubuntu 24.04, so the open-source
rem SOFA (Linux build) can run while Smart App Control stays on.
rem Needs administrator rights (Windows asks "Do you want to allow...?" - click Yes) and a restart.
net session 1>NUL 2>&1
if errorlevel 1 (
  powershell -NoProfile -Command "Start-Process -FilePath '%~f0' -Verb RunAs"
  exit /b
)
echo Installing WSL and Ubuntu 24.04 (several minutes)...
wsl.exe --install -d Ubuntu-24.04
echo.
echo ===================================================================
echo  Next: RESTART the computer when asked (or now).
echo  After the restart an Ubuntu window opens: choose a user name and a
echo  password (remember it). Then double-click w1_wsl_setup.bat.
echo ===================================================================
pause
