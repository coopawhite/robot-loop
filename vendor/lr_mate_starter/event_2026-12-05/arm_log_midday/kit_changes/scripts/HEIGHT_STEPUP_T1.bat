@echo off
rem T1 height step-up over the sheet centre: 100, 200, 300, 400, 500 mm, then back down. Dry run first.
rem The arm only moves while you hold the deadman (T1). Close this window to cancel.
cd /d "%~dp0.."
title Height step-up (T1, deadman only)
.venv\Scripts\python.exe tools\height_stepup.py
