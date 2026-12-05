@echo off
rem BUILD_DRY.bat ["what to build"] - REAL cameras, but every plan only goes to the pretend controller (dry run).
rem Nothing moves.  Checks the sentence, the bricks it sees, the design and that every move passes the dry run.
rem No sentence given: it asks (Enter = build a tower 4 bricks high).
rem Runs:  python -m buildloop "<sentence>" --mode dry --yes      Log: runs\build_dry_<time>.txt
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title Build loop - DRY (real cameras, dry runs only, nothing moves)
set "WHAT="
:args
if "%~1"=="" goto argsdone
if defined WHAT (call set "WHAT=%%WHAT%% %~1") else (set "WHAT=%~1")
shift
goto args
:argsdone
if not defined WHAT set /p "WHAT=What should it build? [Enter = build a tower 4 bricks high]: "
if not defined WHAT set "WHAT=build a tower 4 bricks high"
echo.
echo DRY: "%WHAT%" - real cameras, dry runs only. The arm does not move.
echo Dry mode cannot see bricks move, so "placed" here means "the plan passed", not "it would land right".
echo The real arm refuses anything past Y 500; dry allows up to Y 620, so keep builds near the robot.
echo.
%PY% -m buildloop "%WHAT%" --mode dry --yes --session build_dry_%TS% 2>&1 | %PY% tools\tee_log.py runs\build_dry_%TS%.txt
echo.
echo Log: runs\build_dry_%TS%.txt   Plans and dry runs: runs\buildloop\build_dry_%TS%\plans\
echo Done - tell Claude.
pause
