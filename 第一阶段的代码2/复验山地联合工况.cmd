@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
set "MOUNTAIN_PYTHON=python"
if exist "%~dp0.venv\Scripts\python.exe" set "MOUNTAIN_PYTHON=%~dp0.venv\Scripts\python.exe"
if defined VIRTUAL_ENV if exist "%VIRTUAL_ENV%\Scripts\python.exe" set "MOUNTAIN_PYTHON=%VIRTUAL_ENV%\Scripts\python.exe"
"%MOUNTAIN_PYTHON%" "%~dp0tools\experiments\large_mountain_ground_cycle.py" --condition noise_delay_actuator --takeoff-controller preview_matched --stress combined --shutdown-profile septic --seed 6600 --view
set "rc=%errorlevel%"
if not "%rc%"=="0" echo 复验未通过或运行出错，请查看上方输出及代码2的 README.md。
pause
exit /b %rc%
