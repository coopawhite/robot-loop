@echo off
rem Section 7: cup on the top centre of tower_4 brick 1 (khaki_tall_2x4, level 0).
rem Made by issue21\make_bats.py from issue21\config.json; edit the config and re-run it rather than this file.
cd /d "%~dp0..\.."
title BRICK tower_4 1
.venv\Scripts\python.exe issue21\record.py brick tower_4 khaki_tall_2x4 0 --n 1
set RC=%errorlevel%
.venv\Scripts\python.exe issue21\build_answers.py >nul 2>&1
if not "%RC%"=="0" goto stay
timeout /t 4 /nobreak >nul 2>&1
exit /b 0
:stay
echo.
echo Window stays open: check the line above, then press any key to close.
pause >nul
exit /b 1
