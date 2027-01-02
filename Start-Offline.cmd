@echo off
cd /d "%~dp0"
if exist "RawImuLive.exe" (
    start "" "RawImuLive.exe" --no-autostart --renderer canvas
) else (
    python src\rawimu_live.py --no-autostart --renderer canvas
    if errorlevel 1 pause
)
