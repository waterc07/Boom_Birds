@echo off
setlocal
set "URL=http://127.0.0.1:8765/flat.html"
set "S=/home/waterc/workspace/Boom_Birds/companion/ros2_ws/flight/rmuc2027_station/station.sh"
wsl.exe -d Ubuntu-24.04 --exec /bin/bash %S% check >nul 2>&1
if not errorlevel 1 goto ready
powershell.exe -NoProfile -Command "Start-Process -FilePath 'wsl.exe' -WindowStyle Hidden -ArgumentList '-d Ubuntu-24.04 --exec /bin/bash /home/waterc/workspace/Boom_Birds/companion/ros2_ws/flight/rmuc2027_station/station.sh serve'"
for /l %%I in (1,1,20) do (
    wsl.exe -d Ubuntu-24.04 --exec /bin/bash %S% check >nul 2>&1
    if not errorlevel 1 goto ready
    powershell.exe -NoProfile -Command "Start-Sleep -Milliseconds 600"
)
echo Cannot start Boom Birds station. Check WSL and port 8765.
pause
exit /b 1
:ready
if /i "%~1"=="--uc" set "URL=http://127.0.0.1:8765/?page=plan"
if /i "%~1"=="--check" exit /b 0
start "" "%URL%"
exit /b 0
