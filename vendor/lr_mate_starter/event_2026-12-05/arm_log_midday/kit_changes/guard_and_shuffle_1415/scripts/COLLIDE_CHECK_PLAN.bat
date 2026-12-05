@echo off
rem Collision guard: check the newest plan in runs\realarm\ and in runs\brick_shuffle\ against the static model
rem (camera poles, robot base, trolley handrail, the arm itself, the held brick, big wrist turns low down).
rem No cameras, no robot: nothing moves.  Log: runs\collide_check.txt
cd /d "%~dp0.."
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
.venv\Scripts\python.exe -m collide check --newest > runs\collide_check.txt 2>&1
type runs\collide_check.txt
echo.
echo Done - NO! lines are moves the guard refuses - log in runs\collide_check.txt
pause
