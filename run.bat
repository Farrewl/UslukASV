@echo off
rem Wrapper root: teruskan ke launcher kanonis (modules\scripts\run.bat).
call "%~dp0modules\scripts\run.bat" %*
exit /b %ERRORLEVEL%
