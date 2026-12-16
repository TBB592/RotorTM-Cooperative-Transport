@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
call check-rotortm.cmd --quiet
if errorlevel 1 goto fail
echo 三机无风场先验试验，后台仿真，不启动 RViz
choice /C 12345 /N /M "1 静风和误报配对   2 普通风廊   3 强风   4 四组全跑   5 退出 "
if errorlevel 5 exit /b 0
if errorlevel 4 goto all
if errorlevel 3 goto high
if errorlevel 2 goto normal
set "cases=静风 误报"
goto run
:normal
set "cases=风廊"
goto run
:high
set "cases=强风"
goto run
:all
set "cases=静风 误报 风廊 强风"
:run
wsl.exe -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./未知扰动配对.sh --cases %cases% --groups E --seeds 1
if errorlevel 1 goto fail
echo 运行结束，请核对开发配对记录及验收结果。
pause
exit /b 0
:fail
echo 运行失败或存在未通过的工况，请检查已保留的记录。
pause
exit /b 1
