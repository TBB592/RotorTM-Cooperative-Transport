@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
echo Legacy circle: start the ground scene, then run the circle entry.
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-rotortm.sh
pause
