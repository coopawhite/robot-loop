@echo off
rem What is recorded and what is missing.
rem Made by issue21\make_bats.py from issue21\config.json; edit the config and re-run it rather than this file.
cd /d "%~dp0..\.."
title SHOW
.venv\Scripts\python.exe issue21\record.py show
set RC=%errorlevel%
.venv\Scripts\python.exe issue21\build_answers.py >nul 2>&1
if not "%RC%"=="0" goto stay
timeout /t 10 /nobreak >nul 2>&1
exit /b 0
:stay
echo.
echo Window stays open: check the line above, then press any key to close.
pause >nul
exit /b 1
