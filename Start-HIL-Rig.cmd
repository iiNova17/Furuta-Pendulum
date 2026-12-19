@echo off
setlocal
rem Hardware in the loop: Simulink (furuta_harness, Rig = Hardware) runs the hybrid controller and drives the rig
rem through the ESP32 (firmware 1.16+, host mode; its clip, slew, travel and current trips stay active).
rem Opens MATLAB with furuta_harness loaded on the real rig. Pressing Run in Simulink starts the HIL bridge on the
rem serial port (it zeroes the arm where it is), waits for the rig, then runs the scenario in real time.
rem Options: Start-HIL-Rig.cmd [scenario]   (default swingup; the port is the bridge block's Port, COM11)
set "ROOT=%~dp0"
set "SCEN=%~1"
if "%SCEN%"=="" set "SCEN=swingup"
set "PY=%ROOT%.venv\Scripts\python.exe"
if not exist "%PY%" (
    echo Run Setup-Furuta-Lab.ps1 once to install the local environment.
    pause
    exit /b 1
)
where matlab >nul 2>nul
if errorlevel 1 (
    echo MATLAB is not on the PATH. Add its bin folder, for example D:\MATLAB\R2023b\bin.
    pause
    exit /b 1
)
echo.
echo  HARDWARE IN THE LOOP - Simulink drives the motor
echo  -------------------------------------------------
echo   - Furuta Lab is closed (the bridge needs the ESP32's serial port)
echo   - the centre pin is removed, the arm is at its centre, the pendulum hangs still
echo   - 12 V is on and the area around the arm is clear
echo.
echo  Pressing Run in Simulink moves the motor. Centre the arm before every Run.
echo  Close this window now if any of these is not true.
pause
start "" matlab -sd "%ROOT%matlab\simulink_r2023a" -r "harness_setup; harness_load('ctrl_hybrid.slx', '%SCEN%', 'Rig', 'Hardware')"
echo.
echo  MATLAB opens furuta_harness on the real rig. Press Run: a bridge window opens, the run starts when it
echo  shows READY. For the next run, centre the arm and press Run again.
timeout /t 10 >nul
