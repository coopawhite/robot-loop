@echo off
rem T1: put the held brick down where the arm is now, let go, then up to 300 mm and park (wrist back to 0 at 300 mm).
rem Collision check and dry run first. The arm only moves while the deadman is held.
cd /d "%~dp0.."
title Put the brick down here (T1, deadman)
.venv\Scripts\python.exe tools\place_here.py
if errorlevel 1 pause
