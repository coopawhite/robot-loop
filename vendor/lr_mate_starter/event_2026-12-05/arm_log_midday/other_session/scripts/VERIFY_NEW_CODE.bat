@echo off
rem Run the new-code test files (no robot, no cameras needed). Moves nothing.
rem Log: runs\verify_new_code.txt
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
set "LOG=runs\verify_new_code.txt"
set PASSED=0
set FAILED=0
set "FAILLIST="
echo Verify new code %DATE% %TIME% > "%LOG%"
call :run tests\test_servo.py
call :run tests\test_realarm.py
call :run tests\test_realcam.py
call :run tests\test_practice.py
call :run tests\test_hackathon.py
if exist tests\test_toolcal.py call :run tests\test_toolcal.py
if exist tests\test_bricks.py call :run tests\test_bricks.py

echo. >> "%LOG%"
echo SUMMARY: %PASSED% test files passed, %FAILED% failed.%FAILLIST% >> "%LOG%"
echo.
echo SUMMARY: %PASSED% test files passed, %FAILED% failed.%FAILLIST%
echo Full log: %LOG%
echo Done - tell Claude.
pause
exit /b 0

:run
echo Running %1 ...
echo. >> "%LOG%"
echo ===== %1 >> "%LOG%"
python %1 >> "%LOG%" 2>&1
if errorlevel 1 (
  echo   FAILED %1
  echo ===== FAILED %1 >> "%LOG%"
  set /a FAILED+=1
  set "FAILLIST=%FAILLIST% %~n1"
) else (
  echo   passed %1
  set /a PASSED+=1
)
exit /b 0
