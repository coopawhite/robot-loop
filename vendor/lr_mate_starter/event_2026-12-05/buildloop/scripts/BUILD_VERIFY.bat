@echo off
rem Runs the build-loop tests on this PC (pretend cell only: nothing talks to the robot).
cd /d "%~dp0.."
set PYTHONUTF8=1
echo Testing the build loop. This takes about 5 minutes. Log: runs\build_verify.txt
".venv\Scripts\python.exe" -m pytest -q tests\test_buildloop_language.py tests\test_buildloop_perception.py tests\test_buildloop_core.py tests\test_buildloop_e2e.py tests\test_buildloop_export.py tests\test_bricks.py > runs\build_verify.txt 2>&1
type runs\build_verify.txt | more
echo.
echo Expected: everything passes except 2 known test_bricks failures (old 150 mm height limit). The export tests skip on this PC if the team repo is not here.
pause
