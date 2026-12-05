@echo off
rem BUILD_EVALUATE_T1.bat [RUNS] [--servo] - the fixed test on THE REAL ARM.  T1 ONLY, DEADMAN HELD.
rem CURRENTLY PAUSED until the collision guard is installed (issue #73): stops at once without it.
rem A tower of 2 at the sheet centre (PR[21]), RUNS times (default 3), one try per brick, memory FROZEN
rem (nothing learnt), both bricks taken back off after each run.  Score = towers stacked / runs.
rem Results are added to runs\buildloop\evaluations.jsonl so memory versions can be compared.
rem Runs:  python -m buildloop evaluate RUNS --mode real [--servo]     Nothing moves until you type yes.
rem No screen-copy log here: the real run must own this window.  Log: runs\buildloop\build_evaluate_t1_<time>\log.txt
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title BUILD EVALUATE - REAL ARM (T1, deadman)
set "RUNS=3"
set "SERVO="
:args
if "%~1"=="" goto argsdone
if /i "%~1"=="--servo" (set "SERVO=--servo") else (set "RUNS=%~1")
shift
goto args
:argsdone
echo %RUNS%| findstr /r "^[0-9][0-9]*$" >nul
if errorlevel 1 (
  echo "%RUNS%" is not a number. Example: BUILD_EVALUATE_T1.bat 3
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
echo   [ ] the sheet centre clear, and two loose 2x4 bricks on the sheet
echo.
echo TEST: %RUNS% towers of 2 %SERVO%.
echo   1. It says what it will do and asks for  yes.  Nothing moves before that.
echo   2. It parks, looks, then each move: dry run, 5 s countdown, HOLD THE DEADMAN.
echo   If any real run stops - deadman let go, readback, a failed park - the session ENDS
echo   at once, no retry.  It may then ask for one more yes: that one switches the cup
echo   off with tools\cup_off.py, a T1 run with the deadman.  No yes: do it on the pendant.
echo.
echo Close this window now to cancel, or
pause
echo %DATE% %TIME%  BUILD_EVALUATE_T1 %RUNS% %SERVO%  log in runs\buildloop\build_evaluate_t1_%TS%\log.txt> runs\build_evaluate_t1_%TS%.txt
echo.
%PY% -m buildloop evaluate %RUNS% --mode real %SERVO% --session build_evaluate_t1_%TS%
echo.
echo Finished.  Score history: runs\buildloop\evaluations.jsonl
echo Log: runs\buildloop\build_evaluate_t1_%TS%\log.txt  - tell Claude.
pause
