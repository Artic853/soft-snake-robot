@echo off
rem Rev E in PyElastica (Cosserat rod), 12 s; opens the animation when done (about a minute).
cd /d "%~dp0.."
wsl.exe --cd "%CD%" -- bash wsl/run.sh pyelastica reve 12
if errorlevel 1 pause
