@echo off
rem Which tool markers (48 / 49 on the gripper bar) can pole cameras A and B see, and how big are they?
rem Read only: uses the cameras, never talks to the robot, never moves anything.
rem Log: runs\marker_check.txt   Pictures: runs\realcam\toolcal_<time>\visible_A.jpg / visible_B.jpg
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
echo Looking for markers 48 and 49 with cameras A and B (Enter = look again, q = quit) ...
python -m realcam.toolcal --visible --log runs\marker_check.txt
echo.
echo Done - log in runs\marker_check.txt - tell Claude.
pause
