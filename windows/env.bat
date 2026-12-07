@echo off
rem Shared settings for the snake scripts. Called by the other .bat files; you do not run it directly.
set "HERE=%~dp0.."
for %%I in ("%HERE%") do set "HERE=%%~fI"
set "SOFA_ROOT=%HERE%\SOFA_v24.06.00_Win64"
set "SOFAPYTHON3_ROOT=%SOFA_ROOT%\plugins\SofaPython3"
set "PYENV=%HERE%\env310"
set "PYTHONHOME=%PYENV%"
set "PYTHONPATH=%SOFA_ROOT%\plugins\SofaPython3\lib\python3\site-packages;%PYENV%\Lib\site-packages"
set "PATH=%PYENV%;%PYENV%\Library\bin;%PYENV%\Scripts;%SOFA_ROOT%\bin;%PATH%"
set "PY=%PYENV%\python.exe"
