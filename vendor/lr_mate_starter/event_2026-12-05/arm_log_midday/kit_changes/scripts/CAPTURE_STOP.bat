@echo off
rem Stop the recording started by CAPTURE_START.bat (it finishes its files cleanly within a second or two).
rem Does NOT stop a robot run.
cd /d "%~dp0.."
if not exist .venv\Scripts\python.exe (echo No .venv in %CD% - run setup first. & pause & exit /b 1)
.venv\Scripts\python.exe -m capture stop
timeout /t 5
