@echo off
rem Collision guard: take pictures with pole cameras A and B, build the World (what stands on the table),
rem save an overlay per camera and a top view.  Reads the arm's position from the controller (read only) to
rem mask the arm out.  Never moves anything.  Pictures: runs\collide\look_<time>\  Log: runs\collide_look.txt
cd /d "%~dp0.."
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
.venv\Scripts\python.exe -m collide look --host auto > runs\collide_look.txt 2>&1
type runs\collide_look.txt
echo.
echo Done - check the pictures named above by eye - log in runs\collide_look.txt
pause
