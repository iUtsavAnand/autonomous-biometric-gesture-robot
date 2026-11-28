@echo off
title WIRELESS ROBOT AI COCKPIT - EXPO 2026
echo ========================================================
echo   WIRELESS ROBOT AI GESTURE AND TRACKING COCKPIT
echo   Camera Module: ESP32-S3 OV2640 (COM6 @ 921600 baud)
echo   Robot Link:    2.4 GHz ESP-NOW Wireless (sub-4ms)
echo ========================================================
echo.

rem Ensure COM6 is not locked by any previous python process
powershell -Command "Get-Process python* -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue" >nul 2>&1

echo [*] Launching Cockpit on COM6...
python "%~dp0wireless_robot_cockpit.py" COM6
if %errorlevel% neq 0 (
    echo.
    echo [!] Cockpit exited with code %errorlevel%.
)
pause
