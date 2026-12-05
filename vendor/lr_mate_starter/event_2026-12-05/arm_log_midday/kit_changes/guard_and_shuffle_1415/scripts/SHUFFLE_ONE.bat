@echo off
cd /d "%~dp0.."
rem One brick shuffle step in T1: checks, dry run, 5 s countdown, then the REAL run while you hold the deadman.
rem Also: SHUFFLE_ONE.bat --at X Y ANGLE (the brick is here), --other-at X Y ANGLE, --clear-stopped, --brick KIND
title Brick shuffle step (T1, deadman)
.venv\Scripts\python.exe tools\brick_shuffle.py %*
echo.
pause
