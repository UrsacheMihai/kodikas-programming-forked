@echo off
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0bringup_flash.ps1"
if errorlevel 1 (
    echo.
    echo [FAILED] Check the error message above.
)
pause
