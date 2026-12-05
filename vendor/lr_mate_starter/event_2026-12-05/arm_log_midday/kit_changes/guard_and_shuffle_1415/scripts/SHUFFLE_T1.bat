@echo off
cd /d "%~dp0.."
rem Brick shuffle in T1: N steps in a row (default 11), stopping at the first problem.  Starting this file is
rem your approval.  Each step: checks (wrist turns only at 300 mm, handrail, collision model), dry run, then a
rem 5 s countdown and the REAL run: the arm moves only while you hold the deadman.  Pictures after each step.
rem The session is recorded (wrist camera, robot pose, screens) in runs\capture\ unless you add --no-capture.
rem Stop between steps: python -m realarm stop.  After any stop read runs\brick_shuffle\STOPPED.txt.
rem Examples:  SHUFFLE_T1.bat 5      SHUFFLE_T1.bat 4 --brick khaki_tall_2x4 --stack-on
title Brick shuffle (T1, deadman)
if "%~1"=="" (.venv\Scripts\python.exe tools\brick_shuffle.py --steps 11) else (.venv\Scripts\python.exe tools\brick_shuffle.py --steps %*)
echo.
pause
