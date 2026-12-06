@echo off
setlocal
rem Set UPBGE_DIR to your UPBGE 0.50 folder (or put blenderplayer.exe on PATH)
if defined UPBGE_DIR (
  set "UPBGE_PLAYER=%UPBGE_DIR%\blenderplayer.exe"
) else (
  set "UPBGE_PLAYER=blenderplayer.exe"
)
set "BLEND_FILE=%~dp0upbge_game\fpv_drone_game.blend"

where "%UPBGE_PLAYER%" >nul 2>&1
if errorlevel 1 if not exist "%UPBGE_PLAYER%" (
  echo [ERROR] UPBGE blenderplayer.exe not found.
  echo Set the UPBGE_DIR environment variable to your UPBGE 0.50 install directory, e.g.:
  echo   set UPBGE_DIR=C:\path\to\upbge-0.50-windows-x64
  pause
  exit /b 1
)

echo Launching DIY ESP32-S3 FPV Drone Simulator (UPBGE 0.50 + C++17 flight_core_sim.dll)...
if "%~1"=="--fullscreen" (
  "%UPBGE_PLAYER%" -f 1920 1080 32 60 "%BLEND_FILE%"
) else (
  "%UPBGE_PLAYER%" -w 1280 720 "%BLEND_FILE%"
)
