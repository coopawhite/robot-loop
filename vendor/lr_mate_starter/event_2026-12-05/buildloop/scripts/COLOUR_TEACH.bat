@echo off
rem COLOUR_TEACH.bat [yellow|khaki] [--dry] - measure one brick colour with the pole cameras and save it
rem (realcam\bricks.json, key colours_buildloop, backup made first).  --dry shows the ranges without saving.
rem Put ONLY bricks of that colour on the sheet.  Cameras only: the arm does NOT move.
rem Runs:  python -m buildloop colour-teach COLOUR       Log: runs\colour_teach_<colour>_<time>.txt
cd /d "%~dp0.."
setlocal
set "PY=python"
if exist .venv\Scripts\python.exe set "PY=.venv\Scripts\python.exe"
set "PYTHONPATH=%CD%"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
if not exist runs mkdir runs
for /f "usebackq delims=" %%t in (`%PY% -c "import time; print(time.strftime('%%Y%%m%%d_%%H%%M%%S'))"`) do set "TS=%%t"
title Build loop - COLOUR TEACH (cameras only, nothing moves)
set "COL=%~1"
set "DRYFLAG="
if /i "%~2"=="--dry" set "DRYFLAG=--dry"
if /i "%~1"=="--dry" (
  set "COL="
  set "DRYFLAG=--dry"
)
if not defined COL set /p "COL=Which colour is on the sheet? Type yellow or khaki, then Enter: "
if not defined COL (
  echo No colour given - nothing done.
  pause
  exit /b 1
)
echo.
echo COLOUR TEACH: %COL%   %DRYFLAG%
echo Cameras only. The arm does not move.
echo   - ONLY the %COL% bricks on the sheet: no other colour, no cubes, no aluminium plate.
echo   - Both cameras must see every brick. Cup parked clear of the cameras.
echo Close this window to cancel, or
pause
%PY% -m buildloop colour-teach %COL% %DRYFLAG% 2>&1 | %PY% tools\tee_log.py runs\colour_teach_%COL%_%TS%.txt
echo.
echo Next: take those bricks off, put the other colour on, and run COLOUR_TEACH.bat again.
echo Then BUILD_LOOK.bat should name every brick's colour right.
echo Log: runs\colour_teach_%COL%_%TS%.txt  - tell Claude.
pause
