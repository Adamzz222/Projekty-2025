@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0run-damaged-landing.ps1" %*
set "GEPARD_EXIT=%ERRORLEVEL%"
if not "%GEPARD_EXIT%"=="0" pause
exit /b %GEPARD_EXIT%
