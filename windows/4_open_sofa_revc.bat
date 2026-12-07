@echo off
rem Opens the SOFA window with Rev C exactly as designed (it stays locked by friction).
call "%~dp0env.bat"
cd /d "%HERE%\sofa_snake"
set SNAKE_PRESET=revc
"%SOFA_ROOT%\bin\runSofa.exe" -l SofaPython3 snake_scene.py
if errorlevel 1 pause
