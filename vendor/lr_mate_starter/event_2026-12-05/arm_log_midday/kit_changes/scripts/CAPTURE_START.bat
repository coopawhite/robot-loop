@echo off
rem Record every camera (A, B, wrist) + robot position (READ ONLY) + laptop screen grabs, until you
rem double-click CAPTURE_STOP.bat.  No preview window.  Saves to runs\capture\DATE_TIME_LABEL\
rem A webcam can be used by ONE program at a time: stop this before a pick or practice run
rem (runs record themselves when CAPTURE_TAP_ON.bat has been used).
rem Optional label:  CAPTURE_START.bat demo1
setlocal
set "LABEL=%~1"
if "%LABEL%"=="" set "LABEL=rec"
cd /d "%~dp0.."
if not exist .venv\Scripts\python.exe (echo No .venv in %CD% - run setup first. & pause & exit /b 1)
title CAPTURE RECORDING - double-click CAPTURE_STOP.bat to stop
.venv\Scripts\python.exe -m capture record --label "%LABEL%"
echo.
echo Recording ended. The folder is in runs\capture\LAST_SESSION.txt. This window closes in 30 s.
timeout /t 30
