@echo off
rem BUILD_SIM.bat ["what to build"] - the build loop on a PRETEND cell: no cameras, no robot, nothing moves.
rem Use it to check a sentence is understood and see the plan.  Pretend bricks: 2 yellow D2 + 2 khaki D7.
rem No sentence given: it asks (Enter = build a tower 4 bricks high).
rem Runs:  python -m buildloop "<sentence>" --mode sim --yes      Log: runs\build_sim_<time>.txt
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title Build loop - SIM (pretend cell, nothing moves)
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
echo SIM: "%WHAT%" on the pretend cell. No cameras, no robot.
echo.
%PY% -m buildloop "%WHAT%" --mode sim --yes --session build_sim_%TS% 2>&1 | %PY% tools\tee_log.py runs\build_sim_%TS%.txt
echo.
echo Log: runs\build_sim_%TS%.txt   Details: runs\buildloop\build_sim_%TS%\
echo Done - tell Claude.
pause
