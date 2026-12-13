@echo off
setlocal
set "SCRIPT_DIR=%~dp0"
set "PY_EXE="

where python >nul 2>nul && set "PY_EXE=python"
if not defined PY_EXE if exist "C:\winIDEA\Python\python.exe" set "PY_EXE=C:\winIDEA\Python\python.exe"
if not defined PY_EXE (
    echo [Export] Error: Python 3 not found in PATH or C:\winIDEA\Python\python.exe
    pause
    exit /b 1
)

"%PY_EXE%" "%SCRIPT_DIR%export_target.py" %*
set "RC=%ERRORLEVEL%"
if "%~1"=="" pause
exit /b %RC%
