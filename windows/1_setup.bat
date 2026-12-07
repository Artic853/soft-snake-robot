@echo off
rem One-time setup:
rem   1. downloads the open-source SOFA v24.06 for Windows (sofa-framework.org, ~1 GB unpacked)
rem      into this folder, unless it is already there;
rem   2. creates a Python 3.10 environment (SOFA v24.06's SofaPython3 needs exactly 3.10);
rem   3. checks that Python can load SOFA.
call "%~dp0env.bat"
if exist "%SOFA_ROOT%\bin\runSofa.exe" goto python
set "ZIP=%HERE%\SOFA_v24.06.00_Win64.zip"
if not exist "%ZIP%" (
  echo Downloading SOFA v24.06 for Windows from GitHub (about 400 MB^)...
  curl.exe -L --fail -o "%ZIP%" https://github.com/sofa-framework/sofa/releases/download/v24.06.00/SOFA_v24.06.00_Win64.zip
  if errorlevel 1 ( echo Download failed. Download the zip by hand from the link above into %HERE% and run this again. & del "%ZIP%" 2>nul & pause & exit /b 1 )
)
echo Unpacking SOFA...
tar.exe -xf "%ZIP%" -C "%HERE%"
if not exist "%SOFA_ROOT%\bin\runSofa.exe" (
  echo Could not find %SOFA_ROOT%\bin\runSofa.exe after unpacking. Check the folder name inside the zip.
  pause & exit /b 1
)
:python
if exist "%PY%" goto check
set "CONDA="
for %%C in ("%USERPROFILE%\miniconda3\Scripts\conda.exe" "%USERPROFILE%\anaconda3\Scripts\conda.exe" "%LOCALAPPDATA%\miniconda3\Scripts\conda.exe" "%ProgramData%\miniconda3\Scripts\conda.exe") do if exist %%C if not defined CONDA set "CONDA=%%~C"
if not defined CONDA (
  echo Could not find conda. Install Miniconda, or edit this file to point at conda.exe.
  pause & exit /b 1
)
echo Creating Python 3.10 environment in %PYENV% (a few minutes, once only)...
rem conda runs on its own Python, so hide the SOFA Python settings from it
set "PYTHONHOME="
set "PYTHONPATH="
"%CONDA%" create -y -p "%PYENV%" -c conda-forge --override-channels python=3.10 numpy matplotlib
if errorlevel 1 ( echo Environment creation failed. & pause & exit /b 1 )
call "%~dp0env.bat"
:check
echo.
echo Checking that Python can load SOFA...
"%PY%" -c "import Sofa, numpy; print('SOFA loaded OK from', Sofa.__file__)"
if errorlevel 1 ( echo SOFA did not load. See sofa_snake\GUIDE.md section 8. & pause & exit /b 1 )
echo.
echo Setup done. Next: 2_run_demo.bat (no window) or 3_open_sofa.bat (SOFA window).
echo For the four-layer controller: 5_hrl_setup.bat, then 7_hrl_gui.bat.
pause
