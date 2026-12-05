@echo off
rem BUILD_DOCTOR.bat - before-session checks for the build loop: cameras give a picture, see the sheet
rem markers, haven't moved, bricks seen and inside the arm's box; plus what the memory has learnt so far.
rem Cameras only: the arm does NOT move.   Runs:  python -m buildloop doctor --mode dry
rem Log: runs\build_doctor_<time>.txt
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title Build loop - DOCTOR (cameras only, nothing moves)
echo DOCTOR: checks the cameras and the cell. The arm does not move.
echo.
%PY% -m buildloop doctor --mode dry --session build_doctor_%TS% 2>&1 | %PY% tools\tee_log.py runs\build_doctor_%TS%.txt
echo.
echo "cameras and cell: OK" means you can go on.  "NOT OK": fix each "problem" line first.
echo Log: runs\build_doctor_%TS%.txt  - tell Claude.
pause
