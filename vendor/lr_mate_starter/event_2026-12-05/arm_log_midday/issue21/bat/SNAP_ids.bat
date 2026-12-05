@echo off
rem Section 3: one picture per webcam (devices 0,1,2,3) to %USERPROFILE%\arm_pictures.
rem Made by issue21\make_bats.py from issue21\config.json; edit the config and re-run it rather than this file.
cd /d "%~dp0..\.."
title SNAP ids
.venv\Scripts\python.exe issue21\snap.py ids 0,1,2,3 --focus 0
set RC=%errorlevel%
.venv\Scripts\python.exe issue21\build_answers.py >nul 2>&1
if not "%RC%"=="0" goto stay
timeout /t 6 /nobreak >nul 2>&1
exit /b 0
:stay
echo.
echo Window stays open: check the line above, then press any key to close.
pause >nul
exit /b 1
