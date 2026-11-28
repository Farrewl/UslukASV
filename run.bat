@echo off
cd /d "%~dp0"
if exist .venv\Scripts\activate.bat (
    call .venv\Scripts\activate.bat
)
if "%GCS_FORWARD%"=="" set GCS_FORWARD=1
if "%GCS_IP%"=="" set GCS_IP=127.0.0.1
if "%GCS_PORT%"=="" set GCS_PORT=14550
python main.py