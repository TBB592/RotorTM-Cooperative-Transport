@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
call check-rotortm.cmd --quiet
if errorlevel 1 goto fail
wsl.exe -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./山地算法对比.sh 6100
if errorlevel 1 goto fail
echo Finished. Check the acceptance results for all three cases.
pause
exit /b 0
:fail
echo Check incomplete or run stopped. Records have been retained.
pause
exit /b 1
