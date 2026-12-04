@echo off
setlocal
cd /d "%~dp0"
set PYTHONIOENCODING=utf-8
set PYTHONDONTWRITEBYTECODE=1
set "H_PYTHON=D:\UR10_Data\H_GROUP\H_UR10_CB3_SHADOW_V1_R4_2\.venv\Scripts\python.exe"
set "TEMP=D:\UR10_Data\H_GROUP\runtime_cache\temp"
set "TMP=%TEMP%"
set "TMPDIR=%TEMP%"
set "MPLCONFIGDIR=D:\UR10_Data\H_GROUP\runtime_cache\matplotlib"
set "XDG_CACHE_HOME=D:\UR10_Data\H_GROUP\runtime_cache\cache"
if not exist "%H_PYTHON%" (
  echo D: Python environment missing: %H_PYTHON%
  exit /b 1
)
"%H_PYTHON%" -B "%~dp0bootstrap.py" --ui %*
if errorlevel 1 pause
endlocal
