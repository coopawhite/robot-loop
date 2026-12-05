@echo off
rem BUILD_VOICE_T1.bat [--servo] - say what to build, then build it on THE REAL ARM.  T1 ONLY, DEADMAN HELD.
rem CURRENTLY PAUSED until the collision guard is installed (issue #73): stops at once without it.
rem Runs:  python -m buildloop listen --mode real [--servo]
rem Listens 6 s on the cell microphone (no microphone or speech model: it asks you to type instead).
rem Your voice never approves motion: you still type  yes, like BUILD_T1.bat.
rem No screen-copy log here: the real run must own this window.  Log: runs\buildloop\build_voice_t1_<time>\log.txt
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title BUILD BY VOICE - REAL ARM (T1, deadman)
set "SERVO="
if /i "%~1"=="--servo" set "SERVO=--servo"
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
echo.
echo What happens, in order:
echo   1. "Listening for 6 s": say what to build, e.g. "build a tower two high".
echo      It prints what it heard.  If it can't listen, type the sentence instead.
echo   2. The cameras look.  NOTHING MOVES.  Only if they can't see the sheet it asks
echo      "park first?" - type yes to park, a real move: countdown, HOLD THE DEADMAN.
echo   3. It prints the plan.  Type  yes  and press Enter.  Voice is never a yes.
echo   4. It parks, then each brick: dry run, 5 s countdown, HOLD THE DEADMAN.
echo   If any real run stops - deadman let go, readback, a failed park - the session ENDS
echo   at once, no retry.  It may then ask for one more yes: that one switches the cup
echo   off with tools\cup_off.py, a T1 run with the deadman.  No yes: do it on the pendant.
echo.
echo Close this window now to cancel, or
pause
echo %DATE% %TIME%  BUILD_VOICE_T1 %SERVO%  log in runs\buildloop\build_voice_t1_%TS%\log.txt> runs\build_voice_t1_%TS%.txt
echo.
%PY% -m buildloop listen --mode real %SERVO% --session build_voice_t1_%TS%
echo.
echo Finished.  Log: runs\buildloop\build_voice_t1_%TS%\log.txt  - tell Claude.
pause
