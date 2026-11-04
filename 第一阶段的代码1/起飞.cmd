@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
echo Optional manual takeoff. The circle entry also requests takeoff when needed.
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./takeoff-rotortm.sh
pause
