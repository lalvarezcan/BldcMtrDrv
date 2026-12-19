@echo off
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_stm32g431.ps1" %*
exit /b %ERRORLEVEL%
