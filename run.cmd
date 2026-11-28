@echo off
cd /d "%~dp0"
if not exist "bin\LumenRoom.exe" (
  call "%~dp0scripts\windows-notice.cmd" buildFirst
  pause >nul
  exit /b 1
)
start "Lumen Room" "bin\LumenRoom.exe"
