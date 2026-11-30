@echo off
setlocal
title FFB wheel demo
cd /d "%~dp0"

echo.
echo  ==========================================
echo   FFB wheel demo  -  vJoy X/Y/Z + torque
echo  ==========================================
echo.

python -c "import sys" >nul 2>nul
if errorlevel 1 goto nopython

python -c "import serial" >nul 2>nul
if errorlevel 1 (
  echo  Installing pyserial and pyvjoyffb ...
  python -m pip install --disable-pip-version-check pyserial pyvjoyffb
  if errorlevel 1 goto nopip
)

python -c "import pyvjoy, sys; sys.exit(0 if hasattr(pyvjoy, 'FFB_Effect_Manager') else 1)" >nul 2>nul
if errorlevel 1 (
  echo  Installing pyvjoyffb ^(vJoy with force feedback^) ...
  python -m pip install --disable-pip-version-check --upgrade pyvjoyffb
  if errorlevel 1 goto nopip
)

python -c "import pyvjoy, sys; sys.exit(0 if pyvjoy.VJoyDevice(1).ffb_supported() else 1)" >nul 2>nul
if errorlevel 1 (
  echo.
  echo  vJoy device 1 does not report force feedback.
  echo  Open vJoyConf, device 1: enable X, Y, Z and "Enable FFB", Apply.
  echo  Also close any other program that uses vJoy.
  echo.
  pause
  exit /b 1
)

echo  Checks passed. Starting the demo.
echo.
echo  - put the wheel in the CENTRE before it arms
echo  - start the game only AFTER this script
echo  - press Ctrl+C to stop
echo.

python vjoy_ffb_demo.py %*
set RC=%ERRORLEVEL%

echo.
if not "%RC%"=="0" echo  Demo exited with code %RC%.
echo  Stopped.
pause
exit /b %RC%

:nopython
echo.
echo  Python not found.
echo  Install Python 3.11 from https://www.python.org/downloads/
echo  and tick "Add python.exe to PATH" during setup.
echo.
pause
exit /b 1

:nopip
echo.
echo  pip install failed. Check the internet connection and try again.
echo  Manual: python -m pip install pyserial pyvjoyffb
echo.
pause
exit /b 1
