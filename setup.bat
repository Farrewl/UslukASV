@echo off
rem Wrapper root: teruskan ke setup kanonis (modules\scripts\setup.bat).
call "%~dp0modules\scripts\setup.bat" %*
exit /b %ERRORLEVEL%
