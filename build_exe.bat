@echo off
rem Build Windows exe (needs: pip install pyinstaller -r requirements.txt)
setlocal
cd /d "%~dp0" || exit /b 1
if not defined PYTHON set "PYTHON=python"
set "VERSION=2026.12.15-R2"
rem Never let PyInstaller clean a prior installation or its Recordings.
set "OUTPUT=dist\release"
set /a BUILD_NUMBER=1 >nul
:choose_output
if not exist "%OUTPUT%" goto reserve_output
set /a BUILD_NUMBER+=1 >nul
set "OUTPUT=dist\release_%BUILD_NUMBER%"
goto choose_output

:reserve_output
mkdir "%OUTPUT%" || goto fail
set "APP=%OUTPUT%\RawImuLive"
set "ZIP=%OUTPUT%\RawImuLive_%VERSION%_Windows.zip"
set "BUILD_EXCLUDES=--exclude-module IPython --exclude-module matplotlib --exclude-module scipy --exclude-module pytest --exclude-module PySide6 --exclude-module PyQt5 --exclude-module PyQt6"

echo Building folder distribution
"%PYTHON%" -m PyInstaller --onedir --windowed --name RawImuLive ^
    --paths "%CD%\.vendor" --add-data "%CD%\assets;assets" %BUILD_EXCLUDES% ^
    --hidden-import pyopengltk.win32 --hidden-import OpenGL.platform.win32 ^
    --distpath "%OUTPUT%" --workpath build --specpath build src\rawimu_live.py
if errorlevel 1 goto fail

if /i not "%~1"=="onefile" goto templates
echo Optional onefile build
"%PYTHON%" -m PyInstaller --onefile --windowed --name RawImuLive_onefile ^
    --paths "%CD%\.vendor" --add-data "%CD%\assets;assets" %BUILD_EXCLUDES% ^
    --hidden-import pyopengltk.win32 --hidden-import OpenGL.platform.win32 ^
    --distpath "%OUTPUT%" --workpath build --specpath build src\rawimu_live.py
if errorlevel 1 goto fail

:templates
if not exist "%APP%\RawImuLive.exe" goto fail
for %%F in (examples\imu_models.example.json examples\formats.example.json LICENSE RELEASE.md) do (
    copy /y "%%F" "%APP%\" >nul || goto fail
)
mkdir "%APP%\docs\images" || goto fail
copy /y docs\protocol.md "%APP%\docs\" >nul || goto fail
rem Only include documentation images referenced by the user guide.
for %%F in (ui_python_status_overview ui_python_status_analysis ui_python_axis_analysis ui_python_gpimu_monitor ui_python_replay_timeline ui_python_performance_stats ui_python_performance_allan ui_python_performance_smoothing ui_python_command_view) do (
    copy /y "docs\images\%%F.png" "%APP%\docs\images\" >nul || goto fail
)
"%PYTHON%" -m zipfile -c "%ZIP%" "%APP%" || goto fail
"%PYTHON%" -m zipfile -t "%ZIP%" || goto fail

echo.
echo EXE: %APP%\RawImuLive.exe
echo ZIP: %ZIP%
echo Templates: %APP%\*.example.json
echo F8 recordings: "%LOCALAPPDATA%\RawImuLive\Recordings" or "%APP%\Recordings"
if /i "%~1"=="onefile" echo Optional: %OUTPUT%\RawImuLive_onefile.exe
exit /b 0

:fail
echo Build failed. Check the errors above. Do not distribute %OUTPUT%.
exit /b 1
