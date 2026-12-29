@echo off
setlocal
cd /d "%~dp0"
python -m feedback_agent.demo --open %*
set "demo_exit=%ERRORLEVEL%"
if not "%demo_exit%"=="0" (
  echo.
  echo Demo did not start. Python 3.11+ is required.
  echo You can also run: python -m feedback_agent.demo --backend script --open
  pause
)
exit /b %demo_exit%
