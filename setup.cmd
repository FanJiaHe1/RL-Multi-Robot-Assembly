@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  if defined IAR_PYTHON (
    "%IAR_PYTHON%" -m venv .venv
  ) else (
    py -3.10 -m venv .venv
  )
)
if not exist ".venv\Scripts\python.exe" exit /b 1
".venv\Scripts\python.exe" -c "import sys; assert sys.version_info[:2]==(3,10)" || exit /b 1
if defined IAR_WHEELS (
  ".venv\Scripts\python.exe" -m pip install --no-index --find-links "%IAR_WHEELS%" -r requirements.txt
) else (
  ".venv\Scripts\python.exe" -m pip install -r requirements.txt
)
if errorlevel 1 exit /b 1
".venv\Scripts\python.exe" -m pip check || exit /b 1
call run.cmd check
