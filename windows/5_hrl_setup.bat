@echo off
rem One-time extra setup for the four-layer controller (folder sofa_snake\hrl):
rem installs PyTorch (CPU) and Gymnasium into the Python 3.10 environment from 1_setup.bat.
call "%~dp0env.bat"
if not exist "%PY%" ( echo Run 1_setup.bat first. & pause & exit /b 1 )
echo Installing PyTorch (CPU build, about 200 MB) and Gymnasium...
"%PY%" -m pip install torch --index-url https://download.pytorch.org/whl/cpu
"%PY%" -m pip install gymnasium
"%PY%" -c "import torch, gymnasium, Sofa; print('torch', torch.__version__, '/ gymnasium', gymnasium.__version__, '/ SOFA OK')"
if errorlevel 1 ( echo Something did not install. See hrl\HRL_GUIDE.md section 2. & pause & exit /b 1 )
echo.
echo Done. Next: 6_hrl_ilos.bat (classical brain, no window) or 7_hrl_gui.bat (SOFA window).
pause
