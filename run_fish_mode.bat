@echo off
cd /d "%~dp0"
where py >nul 2>nul
if errorlevel 1 (
  echo Python launcher not found. Install Python 3.10+ and enable Add Python to PATH.
  pause
  exit /b 1
)
if not exist .venv (
  echo Creating Python virtual environment...
  py -3 -m venv .venv
  if errorlevel 1 pause & exit /b 1
)
call .venv\Scripts\activate.bat
python -c "import cv2, numpy, requests" >nul 2>nul
if errorlevel 1 (
  echo Installing Python dependencies...
  python -m pip install --upgrade pip
  pip install -r requirements.txt
  if errorlevel 1 pause & exit /b 1
)
python fish_controller.py
pause
