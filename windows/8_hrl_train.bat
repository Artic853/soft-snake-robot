@echo off
rem Trains the PPOC brain in SOFA. Usage: 8_hrl_train.bat [workers] [hours] [name]
rem   8_hrl_train.bat 6 12 ppoc      6 SOFA processes for 12 hours (leave 1-2 cores free)
rem Progress: sofa_snake\hrl\runs\<name>\log.csv ; checkpoints latest.pt and best.pt.
rem Stop any time with Ctrl+C; continue later with:
rem   "%PY%" train.py --resume runs\<name>\latest.pt --name <name> ...
call "%~dp0env.bat"
set "W=%~1" & set "H=%~2" & set "N=%~3"
if "%W%"=="" set "W=4"
if "%H%"=="" set "H=8"
if "%N%"=="" set "N=ppoc"
cd /d "%HERE%\sofa_snake\hrl"
"%PY%" train.py --workers %W% --hours %H% --name %N%
pause
