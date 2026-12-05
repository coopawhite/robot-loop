@echo off
cd /d "%~dp0.."
rem Where the brick is, what is next, and the last stop (if any).  Moves nothing.
.venv\Scripts\python.exe tools\brick_shuffle.py --status %*
echo.
pause
