@echo off
rem BUILD_T1.bat ["what to build"] [--servo] - THE REAL ARM.  T1 ONLY, DEADMAN HELD.
rem CURRENTLY PAUSED until the collision guard is installed (issue #73): stops at once without it.
rem Runs:  python -m buildloop "<sentence>" --mode real [--servo]
rem Nothing moves until you type yes.  Every move: plan file, collision guard, dry run on the pretend controller,
rem then the existing real run (python -m realarm run PLAN --real --deadman-start --vacuum none), 5 s countdown.
rem No screen-copy log here: the real run must own this window (realarm checks it is a real terminal).
rem Logs: runs\buildloop\build_t1_<time>\log.txt (and steps.jsonl, plans\), each real run in runs\realarm\.
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title BUILD - REAL ARM (T1, deadman)
set "WHAT="
set "SERVO="
:args
if "%~1"=="" goto argsdone
if /i "%~1"=="--servo" (
  set "SERVO=--servo"
  shift
  goto args
)
if defined WHAT (call set "WHAT=%%WHAT%% %~1") else (set "WHAT=%~1")
shift
goto args
:argsdone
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
if not defined WHAT set /p "WHAT=What should it build? [Enter = move the yellow brick 2 studs right]: "
if not defined WHAT set "WHAT=move the yellow brick 2 studs right"
echo.
echo What happens, in order:
echo   1. The cameras look.  NOTHING MOVES.  Only if they can't see the sheet it asks
echo      "park first?" - type yes to park, a real move: countdown, HOLD THE DEADMAN.
echo   2. It prints the plan and asks for  yes  once.  Type yes, press Enter.  Anything else cancels.
echo   3. It parks, a real move: 5 s countdown, HOLD THE DEADMAN.  Then it looks again.
echo   4. Each brick: dry run, 5 s countdown, HOLD THE DEADMAN.  Every plan starts and
echo      ends at park, clear of the cameras, and the wrist turns only up at 300 mm.
echo   5. At the end it parks, looks, and says how many bricks are in place.
echo   If any real run stops - deadman let go, readback, a failed park - the session ENDS
echo   at once, no retry.  It may then ask for one more yes: that one switches the cup
echo   off with tools\cup_off.py, a T1 run with the deadman.  No yes: do it on the pendant.
echo.
echo Building: "%WHAT%"  %SERVO%
echo Close this window now to cancel, or
pause
echo %DATE% %TIME%  BUILD_T1 "%WHAT%" %SERVO%  log in runs\buildloop\build_t1_%TS%\log.txt> runs\build_t1_%TS%.txt
echo.
%PY% -m buildloop "%WHAT%" --mode real %SERVO% --session build_t1_%TS%
echo.
echo Finished.  Log: runs\buildloop\build_t1_%TS%\log.txt  - tell Claude.
pause
