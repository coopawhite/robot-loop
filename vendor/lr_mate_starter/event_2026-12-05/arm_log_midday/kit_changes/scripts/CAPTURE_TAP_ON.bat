@echo off
rem From now on every realarm run --servo, realarm practice and realcam find records its own camera streams
rem (plus robot position READ ONLY and screen grabs) into runs\capture\DATE_TIME_tap-COMMAND\.
rem It never changes what the run sees.  Undo with CAPTURE_TAP_OFF.bat.
cd /d "%~dp0.."
if not exist .venv\Scripts\python.exe (echo No .venv in %CD% - run setup first. & pause & exit /b 1)
.venv\Scripts\python.exe -m capture tap on
timeout /t 5
