@echo off
rem Local Gazebo + SITL only; platform moves at 1 m/s.
call "%~dp0run-landing.cmd" -Speed 1 %*
exit /b %ERRORLEVEL%
