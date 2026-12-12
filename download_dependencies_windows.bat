@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist wheels mkdir wheels
py -3.11 -m pip download --only-binary=:all: --python-version 311 --implementation cp --abi cp311 --platform win_amd64 -r requirements.txt -d wheels
if errorlevel 1 (echo Dependency download failed. Check internet and Python Launcher.& pause & exit /b 1)
echo Ready. Copy the whole project folder, including wheels, to the offline PC.
pause
