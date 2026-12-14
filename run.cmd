@echo off
setlocal
cd /d "%~dp0"
set PYTHONUTF8=1
set PYTHONDONTWRITEBYTECODE=1
if not exist ".venv\Scripts\python.exe" (
  echo Run setup.cmd with Python 3.10 first.
  exit /b 1
)
".venv\Scripts\python.exe" -B portfolio.py %*
exit /b %errorlevel%
