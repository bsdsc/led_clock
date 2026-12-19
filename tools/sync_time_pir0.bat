@echo off
:: Sync time, then send PIR 0 to disable the PIR.
chcp 65001 >nul
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0sync_time_pir0.ps1" %*
echo.
pause
