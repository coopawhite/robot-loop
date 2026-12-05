@echo off
rem T1 brick ROTATE run, NO typing.  Starting this file is your approval.
rem Finds the bricks, plans: pick the brick nearest the sheet centre, turn it 90 deg with the wrist (R[15]),
rem put it back down, then dry runs that plan on the pretend controller.  Only if the dry run PASSED: a 5 s
rem countdown and the REAL run.  The arm only moves while you hold the deadman (T1).  Close this window to cancel.
rem Other angle: BRICK_ROTATE_T1.bat 45    Log: runs\bricks_rotate_<time>.txt
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
title Brick rotate (T1, deadman only)
if "%~1"=="" (python tools\run_bricks.py rotate 90) else (python tools\run_bricks.py rotate %*)
echo.
pause
