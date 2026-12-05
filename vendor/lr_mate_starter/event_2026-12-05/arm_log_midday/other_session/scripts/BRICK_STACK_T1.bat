@echo off
rem T1 brick STACK run, NO typing.  Starting this file is your approval.
rem Finds the bricks, plans: the next nearest brick onto the brick nearest the sheet centre, studs in sockets
rem (turned with the wrist to line up), then dry runs that plan on the pretend controller.  Only if the dry run
rem PASSED: a 5 s countdown and the REAL run.  The arm only moves while you hold the deadman (T1).
rem Close this window to cancel.  Three high: BRICK_STACK_T1.bat 3 (D2: 3 at most)   Log: runs\bricks_stack_<time>.txt
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
title Brick stack (T1, deadman only)
if "%~1"=="" (python tools\run_bricks.py stack 2) else (python tools\run_bricks.py stack %*)
echo.
pause
