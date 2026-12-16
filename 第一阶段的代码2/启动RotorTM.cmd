@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
if /I "%~1"=="--check" goto check
if /I "%~1"=="--verify-run" goto verify
call check-rotortm.cmd --quiet
if errorlevel 1 goto failed
echo RotorTM: start scene and hover ONLY.
echo Synchronous physics clock. Controller and non-ideal settings are in the config folder.
echo Vehicle, load and cable parameters are read from the selected profile.
echo Route, speed limits and external loads are read from the selected mission.
echo Starting Ubuntu and RViz. Please keep this terminal open.
echo Then double-click the start-transport command to begin the selected mission.
echo Press Ctrl+C to stop the simulation.
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current
set "run_status=%errorlevel%"
if not "%run_status%"=="0" echo RotorTM exited with error code %run_status%.
pause
exit /b %run_status%
:failed
pause
exit /b 1
:check
call check-rotortm.cmd --quiet
exit /b %errorlevel%
:verify
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current fixed headless
exit /b %errorlevel%
