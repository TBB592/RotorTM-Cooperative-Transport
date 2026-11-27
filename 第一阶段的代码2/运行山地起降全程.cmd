@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
set "PYTHONPATH=%LOCALAPPDATA%\SmallUAV\MuJoCo;%PYTHONPATH%"
"D:\ananoda\python.exe" "%~dp0tools\experiments\large_mountain_ground_cycle.py" --view
set "rc=%errorlevel%"
pause
exit /b %rc%
