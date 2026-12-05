@echo off
rem Lens (intrinsics) calibration for pole cameras A then B with the A3 ArUco marker board,
rem then re-solve the camera poses with the new lenses (tools\event_check_cams.py).
rem Cameras only. Nothing here moves the robot. Saves realcam\intrinsics.json.
rem Log: runs\camera_lens_calibrate.txt
cd /d "%~dp0.."
if exist .venv\Scripts\activate.bat call .venv\Scripts\activate.bat
set "PYTHONPATH=%CD%"
if not exist runs mkdir runs
set "LOG=runs\camera_lens_calibrate.txt"
echo Camera lens calibration %DATE% %TIME% > "%LOG%"

call :cam A
call :cam B

echo.
echo ================================================================
echo  Both lenses done. Now re-solving the camera poses with the new
echo  lenses. Put the A3 marker board back FLAT in its usual place on
echo  the table, where both cameras can see it, and step out of view.
echo ================================================================
pause
echo === event check (camera poses with new lenses) >> "%LOG%"
python -u tools\event_check_cams.py 2>&1 | python tools\tee_log.py "%LOG%"
echo.
echo Log saved to %LOG%
echo Done - tell Claude.
pause
exit /b 0

:cam
echo.
echo ================================================================
echo  CAMERA %1 LENS CALIBRATION
echo  1. Pick up the A3 marker board and hold it in front of camera %1.
echo  2. Keep the whole board in view and do not cover the markers.
echo  3. Move it slowly: tilted left, right, up and down, near, far,
echo     and into all four corners of the picture.
echo  4. 20 pictures are taken 2 s apart (about 40 s). Change the
echo     angle or position a little for each picture.
echo ================================================================
echo Press a key when you are holding the board in front of camera %1.
pause
echo === camera %1 >> "%LOG%"
python -u -m realcam calib-intrinsics --cam %1 --live 20 2>&1 | python tools\tee_log.py "%LOG%"
echo.
echo Camera %1 finished. Look above for "rms" and "saved" (a WARNING or
echo "no usable views" means it should be redone).
exit /b 0
