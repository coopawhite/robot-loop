@echo off
rem Acceptance test: where the cameras think the cup is vs where the robot says it is (mm). Under 2 mm is good.
rem Read only: reads curpos and the cameras. Jog between checks on the pendant; this never moves the arm.
rem Log: runs\tool_check.txt
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
python -m realcam.toolcal --check --log runs\tool_check.txt
echo.
echo Done - log in runs\tool_check.txt - tell Claude.
pause
