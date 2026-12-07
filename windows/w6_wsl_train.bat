@echo off
rem Trains the PPOC brain. Usage: w6_wsl_train.bat [workers] [hours] [name]   e.g. 6 12 ppoc
rem Progress: sofa_snake\hrl\runs\<name>\log.csv. Ctrl+C stops; checkpoints are kept.
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh train %1 %2 %3
pause
