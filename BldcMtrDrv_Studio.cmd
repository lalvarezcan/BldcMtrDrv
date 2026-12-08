@echo off
setlocal
set "STUDIO_EXE=%~dp0build\bldcmtrdrv_studio.exe"
if not exist "%STUDIO_EXE%" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0Tools\SimServer\run_sim_ui.ps1" -Rebuild
    exit /b %ERRORLEVEL%
)
start "" "%STUDIO_EXE%" --web-dir "%~dp0Tools\SimServer\web"
