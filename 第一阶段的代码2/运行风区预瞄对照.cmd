@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
call check-rotortm.cmd --quiet
if errorlevel 1 goto fail
wsl.exe -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./风区预瞄对比.sh 6100 7241
if errorlevel 1 goto fail
echo Calculation finished. See stage acceptance for each case.
pause
exit /b 0
:fail
echo Run stopped. Records retained.
pause
exit /b 1
