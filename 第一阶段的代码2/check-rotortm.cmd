@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
powershell.exe -NoProfile -Command "$ErrorActionPreference='Stop'; $s=Get-Service -Name WslService; if ($s.StartType -eq 'Disabled') { Write-Host 'WSL is disabled. Requesting Windows elevation to restore on-demand startup.'; $p=Start-Process -FilePath powershell.exe -Verb RunAs -WindowStyle Hidden -Wait -PassThru -ArgumentList '-NoProfile -Command Set-Service -Name WslService -StartupType Manual -ErrorAction Stop; Start-Service -Name WslService -ErrorAction Stop'; if ($p.ExitCode -ne 0) {exit 1} }; Get-Service -Name WslService | Format-Table Name,Status,StartType"
if errorlevel 1 goto fail
wsl.exe -d Ubuntu-20.04 -u root --cd "%~dp0." -- bash ./check-rotortm.sh
if errorlevel 1 goto fail
echo WSL2, ROS Noetic and RotorTM OK.
if /I not "%~1"=="--quiet" pause
exit /b 0
:fail
echo WSL or ROS check failed. See the first error above.
if /I not "%~1"=="--quiet" pause
exit /b 1
