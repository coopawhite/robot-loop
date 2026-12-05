@echo off
rem Switch the cup air off WITHOUT moving: RO[3] suction and RO[2] blow-off OFF, then read them back.
cd /d "%~dp0.."
title Air off
.venv\Scripts\python.exe tools\air_off.py
pause
