@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
echo 三机山地运输  45 kg  同一条 200.73 秒参考轨迹
echo 请先退出已有山地窗口。三个场景都包含箱体、机体、绳索空气阻力和测量时延。
echo 1  静风基准
echo 2  叠加风廊
echo 3  叠加强阵风，可能未通过验收
choice /c 123 /n /m "请选择 1、2 或 3 "
if errorlevel 4 exit /b 1
if errorlevel 3 (set "mode=strong") else if errorlevel 2 (set "mode=preview") else if errorlevel 1 (set "mode=calm") else exit /b 1
call check-rotortm.cmd --quiet
if errorlevel 1 goto failed
echo 仅悬停。看到 HOVER 后手动点击开始运输.cmd。
wsl.exe -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./start-transport.sh current fixed visual %mode%
if errorlevel 1 goto failed
exit /b 0
:failed
pause
exit /b 1
