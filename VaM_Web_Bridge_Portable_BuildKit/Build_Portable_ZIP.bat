@echo off
setlocal
cd /d "%~dp0"
echo [VaM Bridge] Windows portable build (MVR1/MVR2)
if not exist "g1_vam.calibration.json" goto :missing
if not exist ".venv\Scripts\python.exe" (
  where py >nul 2>nul
  if not errorlevel 1 (
    py -3 -m venv .venv
  ) else (
    python -m venv .venv
  )
  if errorlevel 1 goto :fail
)
".venv\Scripts\python.exe" -m pip install -r requirements-build.txt
if errorlevel 1 goto :fail
".venv\Scripts\python.exe" -m PyInstaller --noconfirm --clean --onedir --console --name VaM_Web_Bridge --collect-submodules scipy --collect-submodules numpy vam_python_bridge.py
if errorlevel 1 goto :fail
if not exist "dist\VaM_Web_Bridge\VaM_Web_Bridge.exe" goto :fail
copy /Y "bridge_config.json" "dist\VaM_Web_Bridge\bridge_config.json" >nul
if errorlevel 1 goto :fail
copy /Y "g1_vam.calibration.json" "dist\VaM_Web_Bridge\g1_vam.calibration.json" >nul
if errorlevel 1 goto :fail
copy /Y "Start_Bridge.bat" "dist\VaM_Web_Bridge\Start_Bridge.bat" >nul
if errorlevel 1 goto :fail
if not exist "dist\VaM_Web_Bridge\_internal" goto :fail
if not exist "portable_output" mkdir "portable_output"
powershell -NoProfile -ExecutionPolicy Bypass -Command "Compress-Archive -LiteralPath 'dist\VaM_Web_Bridge' -DestinationPath 'portable_output\VaM_Web_Bridge_Windows_Portable_Latest.zip' -CompressionLevel Optimal -Force"
if errorlevel 1 goto :fail
if not exist "portable_output\VaM_Web_Bridge_Windows_Portable_Latest.zip" goto :fail
echo.
echo [SUCCESS] portable_output\VaM_Web_Bridge_Windows_Portable_Latest.zip
echo [INFO] This ZIP includes Python runtime; users do not need Python installed.
pause
exit /b 0
:missing
echo [ERROR] g1_vam.calibration.json is missing.
goto :fail
:fail
echo [ERROR] Build failed.
pause
exit /b 1
