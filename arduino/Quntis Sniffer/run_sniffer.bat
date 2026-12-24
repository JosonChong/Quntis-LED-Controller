@echo off
cd /d "%~dp0"
set PIO=%USERPROFILE%\.platformio\penv\Scripts\platformio.exe
if not exist "%PIO%" set PIO=pio
"%PIO%" run -e c3 -t upload
if errorlevel 1 (
  echo.
  echo UPLOAD FAILED - hold BOOT, replug USB, release BOOT, then run again.
  pause
  exit /b 1
)
"%PIO%" device monitor -e c3
pause
