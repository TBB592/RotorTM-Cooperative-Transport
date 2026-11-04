@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./begin-eight.sh
set "run_status=%errorlevel%"
if not "%run_status%"=="0" pause
exit /b %run_status%
