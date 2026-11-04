@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
echo Take off if grounded, fly TWO circles, return and save measured simulation data.
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./circle-rotortm.sh
pause
