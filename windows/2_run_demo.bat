@echo off
rem Runs the crawling configuration without a window (about 8-15 minutes) and saves
rem results\demo.png and results\demo.npz. Extra options are passed through, e.g.
rem   2_run_demo.bat --T 8
call "%~dp0env.bat"
cd /d "%HERE%\sofa_snake"
"%PY%" run_headless.py --demo %*
echo.
echo Plot saved in %HERE%\sofa_snake\results\demo.png
start "" "%HERE%\sofa_snake\results\demo.png"
pause
