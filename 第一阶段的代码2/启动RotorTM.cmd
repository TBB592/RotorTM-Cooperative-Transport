@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
if /I "%~1"=="--check" goto check
if /I "%~1"=="--verify-run" goto verify
echo RotorTM: start scene and hover ONLY.
echo Synchronous physics clock. Controller and non-ideal settings are in the config folder.
echo Paper-scale case: 3 x 0.6 kg UAVs, 1.4 kg load, 1 m cables.
echo Reference speed: 1 m/s. Inertia and propulsion remain explicit proxies.
echo Starting Ubuntu and RViz. Please keep this terminal open.
echo Then double-click the figure-eight command to begin transport.
echo Press Ctrl+C to stop the simulation.
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current
set "run_status=%errorlevel%"
if not "%run_status%"=="0" echo RotorTM exited with error code %run_status%.
pause
exit /b %run_status%
:check
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash -n ./start-transport.sh
exit /b %errorlevel%
:verify
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current fixed headless
exit /b %errorlevel%
