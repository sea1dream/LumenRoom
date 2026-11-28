@echo off
setlocal
cd /d "%~dp0"
where cmake >nul 2>nul
if errorlevel 1 (
  call "%~dp0scripts\windows-notice.cmd" missingCMake
  exit /b 1
)
cmake -S . -B build -DLUMEN_BUILD_GUI=ON -DCMAKE_BUILD_TYPE=Release
if errorlevel 1 exit /b 1
cmake --build build --config Release --parallel
if errorlevel 1 exit /b 1
ctest --test-dir build -C Release --output-on-failure
if errorlevel 1 exit /b 1
call "%~dp0scripts\windows-notice.cmd" buildComplete
exit /b 0
