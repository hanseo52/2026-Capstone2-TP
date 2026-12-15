@echo off
setlocal
cd /d "%~dp0"
where node.exe >nul 2>nul || (echo Node.js is required & pause & exit /b 1)
where matlab.exe >nul 2>nul || (echo MATLAB is required & pause & exit /b 1)
set "TP_VIEW_PORT=18783"
set "TP_VIEW_DOMAIN=83"
set "ROS_DOMAIN_ID=83"
set "TP_VIEW_PREFS=%LOCALAPPDATA%\TP_auto_viewer\prefs83"
if not exist "%TP_VIEW_PREFS%" mkdir "%TP_VIEW_PREFS%"
if not exist "%TP_VIEW_PREFS%\matlabprefs.mat" copy /Y "%APPDATA%\MathWorks\MATLAB\R2024b\matlabprefs.mat" "%TP_VIEW_PREFS%\matlabprefs.mat" >nul
if not exist "%TP_VIEW_PREFS%\matlabprefs.mat" (echo Configure the ROS profile in MATLAB R2024b first. & pause & exit /b 1)
set "MATLAB_PREFDIR=%TP_VIEW_PREFS%"
if /I "%~1"=="sensor" goto sensor
set "VIEW_TASK=tp_view_run('vrx')"
echo Check WSL: ROS_DOMAIN_ID=83 GZ_PARTITION=hsv83 bash run_all.sh
echo Demo: VRX, method 2, red triangle. No changes to the saved model.
goto launch
:sensor
set "VIEW_TASK=tp_view_run('vrx',true)"
echo Check WSL: sensor_gates/run.sh must be ready.
echo VRX: detected gate centers, blue square, command wait OFF.
:launch
start "TP viewer 83" node.exe server.js --open --live
set "LOG=%LOCALAPPDATA%\TP_auto_viewer\run-%RANDOM%.log"
echo Log: %LOG%
matlab.exe -wait -sd "%CD%" -batch "%VIEW_TASK%" -logfile "%LOG%"
if errorlevel 1 echo Check the log above. Confirm the WSL simulator is ready.
echo To close Gazebo run bash stop.sh in the WSL project folder.
pause

