@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
call check-rotortm.cmd --quiet
if errorlevel 1 goto failed
echo RotorTM experimental wind preview. Reference duration 200.73 s.
echo Close any existing mountain scene first. Wait for HOVER, then start manually.
wsl.exe -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current fixed visual preview
if errorlevel 1 goto failed
exit /b 0
:failed
pause
exit /b 1
