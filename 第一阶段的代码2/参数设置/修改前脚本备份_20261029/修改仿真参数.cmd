@echo off
chcp 65001 >nul
if not exist "D:\ananoda\pythonw.exe" (
  echo 未找到 D:\ananoda\pythonw.exe，请检查 Python 安装位置。
  pause
  exit /b 1
)
start "" "D:\ananoda\pythonw.exe" "%~dp0full_parameter_gui.py"
