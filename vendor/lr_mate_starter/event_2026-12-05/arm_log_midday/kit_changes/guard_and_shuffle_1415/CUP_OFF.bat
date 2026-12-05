@echo off
rem Switch the suction cup OFF where the arm is now (a 0 mm TOUCH2 move with R[14] = 0). Drops anything held.
rem Dry run first. In T1 the arm only moves while the deadman is held; this move is 0 mm.
cd /d "%~dp0.."
title Cup off
.venv\Scripts\python.exe tools\cup_off.py
if errorlevel 1 pause
