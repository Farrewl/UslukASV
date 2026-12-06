@echo off
rem Jalankan ASV (lokal/LAN). Python pegang Ctrl+C untuk _cleanup().
setlocal
cd /d "%~dp0"

if not exist .venv\Scripts\python.exe (
    echo ERROR: .venv belum ada. Jalankan setup.bat dulu.
    exit /b 1
)
if not exist rust\aterkia_rust.dll if not exist rust\libaterkia_rust.dll (
    echo ERROR: pustaka Rust tidak ditemukan di rust\. Jalankan setup.bat dulu.
    exit /b 1
)

rem Default aman; nilai yang sudah di-set user di terminal tidak ditimpa.
if "%ASV_ALLOW_NO_GEOFENCE%"=="" set ASV_ALLOW_NO_GEOFENCE=1
if "%ASV_AUTOSTART%"=="" set ASV_AUTOSTART=0
if "%GCS_FORWARD%"=="" set GCS_FORWARD=1
if "%GCS_IP%"=="" set GCS_IP=127.0.0.1
if "%GCS_PORT%"=="" set GCS_PORT=14550

if "%GEOFENCE_POLYGON_ENU%"=="" if "%ASV_ALLOW_NO_GEOFENCE%"=="1" (
    echo [run] PERINGATAN KERAS: GEOFENCE_POLYGON_ENU kosong; geofence dimatikan ^(ASV_ALLOW_NO_GEOFENCE=1^).
    echo [run] Isi poligon arena [x,y] ENU untuk kebutuhan TSI sebelum bertanding.
)

.venv\Scripts\python.exe main.py
endlocal
