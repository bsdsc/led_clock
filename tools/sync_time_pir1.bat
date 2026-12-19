@echo off
:: Sync time, then send PIR 1 to enable the PIR.
chcp 65001 >nul
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0sync_time_pir1.ps1" %*
echo.
pause
