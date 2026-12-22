@echo off
setlocal EnableExtensions
cd /d "%~dp0"

if not exist ".venv\Scripts\python.exe" (
  echo ERROR: .venv belum ada. Jalankan setup.bat dulu.
  exit /b 1
)

.venv\Scripts\python.exe main.py %*
exit /b %ERRORLEVEL%
