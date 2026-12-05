@echo off
rem Runs stop recording their cameras (the default).
cd /d "%~dp0.."
if not exist .venv\Scripts\python.exe (echo No .venv in %CD% - run setup first. & pause & exit /b 1)
.venv\Scripts\python.exe -m capture tap off
timeout /t 5
