@echo off
rem Tool marker calibration: where is the suction cup relative to markers 48 / 49?
rem Guided: YOU jog the arm on the pendant (T1, deadman, slow), then press Enter here for each sample.
rem This only READS the robot position (curpos) and the cameras. It never writes a register or moves the arm.
rem Saves realcam\tool.json (backs up the old one first) only if you answer y at the end.
rem Log: runs\tool_calibrate.txt
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
python -m realcam.toolcal --log runs\tool_calibrate.txt %*
echo.
echo Done - log in runs\tool_calibrate.txt - now run TOOL_CHECK.bat.
pause
