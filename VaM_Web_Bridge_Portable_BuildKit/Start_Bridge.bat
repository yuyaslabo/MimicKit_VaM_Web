@echo off
cd /d "%~dp0"
echo [VaM Bridge] Starting portable Bridge...
"%~dp0VaM_Web_Bridge.exe"
echo.
echo [VaM Bridge] Process finished. Press any key to close.
pause >nul
