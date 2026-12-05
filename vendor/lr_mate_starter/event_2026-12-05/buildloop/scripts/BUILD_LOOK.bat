@echo off
rem BUILD_LOOK.bat - the build loop's eyes only: pole cameras A and B list every brick they see
rem (colour, kind, robot X Y, yaw, top height, confidence).  Cameras only: the arm does NOT move.
rem Runs:  python -m buildloop look --mode dry
rem Log: runs\build_look_<time>.txt   Pictures: runs\buildloop\build_look_<time>\
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title Build loop - LOOK (cameras only, nothing moves)
echo LOOK: cameras only. The arm does not move.
echo If the cup is in front of a camera, park it first with PARK_CLEAR_T1.bat.
echo.
%PY% -m buildloop look --mode dry --session build_look_%TS% 2>&1 | %PY% tools\tee_log.py runs\build_look_%TS%.txt
echo.
echo Log: runs\build_look_%TS%.txt
echo Done - tell Claude if a brick is missing, doubled or the wrong colour.
pause
