@echo off
rem One zip of everything recorded today: capture sessions, realarm REAL runs, realcam find/locate,
rem practice sessions, servo_corrections.jsonl.  Open index.html in the zip.  Nothing is uploaded.
rem Light version without video:  CAPTURE_PACK_TODAY.bat --no-video
cd /d "%~dp0.."
if not exist .venv\Scripts\python.exe (echo No .venv in %CD% - run setup first. & pause & exit /b 1)
.venv\Scripts\python.exe -m capture pack --today %*
echo.
if exist runs\capture\packs\LAST_PACK.txt type runs\capture\packs\LAST_PACK.txt
timeout /t 120
