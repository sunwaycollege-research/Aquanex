@echo off
cd /d "%~dp0"
echo ==============================================
echo      OMNI ROBOT - DUAL MODE CONTROLLER
echo ==============================================
where node >nul 2>nul
if errorlevel 1 (
  echo Node.js is not installed. Install Node.js 20 LTS and try again.
  pause
  exit /b 1
)
if not exist node_modules (
  echo Installing Node.js dependencies...
  call npm install
  if errorlevel 1 pause & exit /b 1
)
start "Robot Dashboard" http://localhost:3000
npm start
pause
