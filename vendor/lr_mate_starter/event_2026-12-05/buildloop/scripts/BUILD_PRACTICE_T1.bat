@echo off
rem BUILD_PRACTICE_T1.bat [N] [--servo] - self-training on THE REAL ARM.  T1 ONLY, DEADMAN HELD.
rem CURRENTLY PAUSED until the collision guard is installed (issue #73): stops at once without it.
rem N small tasks in turn (turn a brick, move one, stack 2, unstack, wall of 2), default 3.  Each is scored and
rem what it learns (aim offsets, press depth) is saved to runs\buildloop\memory.json for the next builds.
rem Runs:  python -m buildloop practice N --mode real [--servo]     Nothing moves until you type yes.
rem No screen-copy log here: the real run must own this window.  Log: runs\buildloop\build_practice_t1_<time>\log.txt
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title BUILD PRACTICE - REAL ARM (T1, deadman)
set "N=3"
set "SERVO="
:args
if "%~1"=="" goto argsdone
if /i "%~1"=="--servo" (set "SERVO=--servo") else (set "N=%~1")
shift
goto args
:argsdone
echo %N%| findstr /r "^[0-9][0-9]*$" >nul
if errorlevel 1 (
  echo "%N%" is not a number. Example: BUILD_PRACTICE_T1.bat 3
  pause
  exit /b 1
)
echo ======================================================================
echo   THIS MOVES THE REAL ARM.  T1 ONLY.
echo   THE ARM ONLY MOVES WHILE YOU HOLD THE DEADMAN.
echo   RELEASE THE DEADMAN OR PRESS THE E-STOP TO STOP AT ONCE.
echo ======================================================================
echo   CURRENTLY PAUSED: real runs are paused until the collision guard is
echo   installed (issue #73). Dry runs and the pretend cell still work.
echo ======================================================================
%PY% -c "import importlib.util as u, sys; sys.exit(0 if u.find_spec('collide') and u.find_spec('collide.__main__') else 1)"
if errorlevel 1 (
  echo.
  echo The collision guard is not on this PC yet, so nothing would move. Use BUILD_DRY.bat for now.
  pause
  exit /b 1
)
echo.
echo Pendant checklist - all of these first:
echo   [ ] PARK_CLEAR_T1.bat run by hand first - a session's first park goes diagonally from wherever the arm is
echo   [ ] TOUCH2 running
echo   [ ] T1
echo   [ ] override 10%%
echo   [ ] nothing on the cup
echo   [ ] cameras clear - nothing in front of pole cameras A and B
echo   [ ] the bricks loose on the sheet, not touching, nearer the robot than Y 500
echo.
echo PRACTICE: %N% tasks %SERVO%.
echo   1. It says what it will do and asks for  yes.  Nothing moves before that.
echo   2. It parks, looks, then each move: dry run, 5 s countdown, HOLD THE DEADMAN.
echo   It also stops by itself after 3 failures in a row.
echo   If any real run stops - deadman let go, readback, a failed park - the session ENDS
echo   at once, no retry.  It may then ask for one more yes: that one switches the cup
echo   off with tools\cup_off.py, a T1 run with the deadman.  No yes: do it on the pendant.
echo.
echo Close this window now to cancel, or
pause
echo %DATE% %TIME%  BUILD_PRACTICE_T1 %N% %SERVO%  log in runs\buildloop\build_practice_t1_%TS%\log.txt> runs\build_practice_t1_%TS%.txt
echo.
%PY% -m buildloop practice %N% --mode real %SERVO% --session build_practice_t1_%TS%
echo.
echo Finished.  Log: runs\buildloop\build_practice_t1_%TS%\log.txt  - tell Claude.
pause
