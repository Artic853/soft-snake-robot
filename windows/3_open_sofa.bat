@echo off
rem Opens the SOFA window with the configuration that crawls. Press Animate.
call "%~dp0env.bat"
cd /d "%HERE%\sofa_snake"
set SNAKE_PRESET=demo
"%SOFA_ROOT%\bin\runSofa.exe" -l SofaPython3 snake_scene.py
if errorlevel 1 pause
