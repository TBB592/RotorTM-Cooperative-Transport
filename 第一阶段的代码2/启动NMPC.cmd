@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
echo Starting box transport with coupled NMPC and fast geometric tracking.
echo Startup holds hover. Use the existing start-transport button to begin.
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current fixed visual nmpc
pause
