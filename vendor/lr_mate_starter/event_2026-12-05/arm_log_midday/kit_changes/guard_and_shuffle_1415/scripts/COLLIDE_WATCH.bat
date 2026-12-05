@echo off
rem Collision guard: run the live watch on the cameras for 60 s and print what it sees (a hand, a brick falling,
rem a camera knocked or covered).  Reads the arm's position (read only) to mask it out.  Never moves anything.
rem Close any other program using the cameras first.  Log: runs\collide_watch.txt
cd /d "%~dp0.."
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
.venv\Scripts\python.exe -m collide watch --seconds 60 --host auto > runs\collide_watch.txt 2>&1
type runs\collide_watch.txt
echo.
echo Done - log in runs\collide_watch.txt
pause
