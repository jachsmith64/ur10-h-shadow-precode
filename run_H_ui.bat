@echo off
setlocal
cd /d "%~dp0"
set PYTHONIOENCODING=utf-8
set PYTHONDONTWRITEBYTECODE=1
where python >nul 2>nul
if errorlevel 1 (
  py -3 "%~dp0bootstrap.py" --ui %*
) else (
  python "%~dp0bootstrap.py" --ui %*
)
if errorlevel 1 pause
endlocal
