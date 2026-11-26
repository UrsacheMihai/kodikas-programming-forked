@echo off
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0pull_calibration.ps1"
if errorlevel 1 (
    echo.
    echo [FAILED] Check the error message above.
)
pause
