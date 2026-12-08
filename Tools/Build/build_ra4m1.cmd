@echo off
REM Build standalone RA4M1 binary for Arduino UNO R4 Minima (no bootloader)
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_ra4m1.ps1" %*
exit /b %ERRORLEVEL%
