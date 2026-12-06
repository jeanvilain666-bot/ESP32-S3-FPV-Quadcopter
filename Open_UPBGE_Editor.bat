@echo off
setlocal
rem Set UPBGE_DIR to your UPBGE 0.50 folder (or put UPBGE blender.exe on PATH)
if defined UPBGE_DIR (
  set "UPBGE_EXE=%UPBGE_DIR%\blender.exe"
) else (
  set "UPBGE_EXE=blender.exe"
)
set "BLEND_FILE=%~dp0upbge_game\fpv_drone_game.blend"
start "" "%UPBGE_EXE%" "%BLEND_FILE%"
