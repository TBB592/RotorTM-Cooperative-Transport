@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
echo 正在无界面计算当前任务。计算完成后会打开浏览器回放。
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current fixed replay
set "run_status=%errorlevel%"
if not "%run_status%"=="0" echo Please check the result or partial-run status above.
pause
exit /b %run_status%
