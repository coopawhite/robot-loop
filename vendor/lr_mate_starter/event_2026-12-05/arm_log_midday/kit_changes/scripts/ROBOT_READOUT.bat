@echo off
rem Read-only: position, registers, frames, tool 1 and alarms from the robot into runs\robot_readout.txt. Changes nothing.
cd /d "%~dp0.."
.venv\Scripts\python.exe tools\robot_readout.py
timeout /t 2 >nul
