@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
echo 正在读取最近一次可回放的山地运输记录。
wsl -d Ubuntu-20.04 -u root --cd "%~dp0." -- /root/rotortm-venv/bin/python ./src/analysis/large_transport_replay.py
set "run_status=%errorlevel%"
if not "%run_status%"=="0" echo Please check the result or partial-run status above.
pause
exit /b %run_status%
