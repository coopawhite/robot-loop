@echo off
rem Snapshot NOW: one full-resolution picture per camera + a screen grab + the robot position (read only).
rem If a recording or a tapped run is going, it takes the snapshot (snaps\ in its folder); otherwise this opens
rem the cameras itself for a second.  Optional shot name:  CAPTURE_SNAPSHOT.bat empty
setlocal
set "LABEL=%~1"
if "%LABEL%"=="" set "LABEL=snap"
cd /d "%~dp0.."
if not exist .venv\Scripts\python.exe (echo No .venv in %CD% - run setup first. & pause & exit /b 1)
.venv\Scripts\python.exe -m capture snap "%LABEL%"
timeout /t 5
