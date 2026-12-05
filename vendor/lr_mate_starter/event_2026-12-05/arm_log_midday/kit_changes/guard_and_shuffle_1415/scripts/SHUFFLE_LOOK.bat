@echo off
cd /d "%~dp0.."
rem Cameras only (moves nothing): find the brick with pole cameras A and B and set where it is.
rem Refuses unless it is found exactly once and the two cameras agree within 6 mm.  Park the arm first.
rem Add --brick khaki_tall_2x4 for a khaki brick, --other to set the OTHER brick (the one stacked on).
title Brick shuffle: look (cameras only)
.venv\Scripts\python.exe tools\brick_shuffle.py --look %*
echo.
pause
