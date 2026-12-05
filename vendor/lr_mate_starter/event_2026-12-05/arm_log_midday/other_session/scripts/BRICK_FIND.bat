@echo off
rem Find the toy bricks with both pole cameras: kind (D2, D7 ...), robot X Y, yaw and top height.
rem Cameras only: moves nothing.  Add --white to also look for white bricks (only on a dark mat).
rem Log: runs\bricks_find_<time>.txt  (pictures in runs\realcam\bricks_<time>)
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
title Brick find (cameras only)
python tools\run_bricks.py find %*
echo.
echo Done - tell Claude if anything looks wrong.
pause
