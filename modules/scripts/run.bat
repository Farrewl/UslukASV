@echo off
setlocal EnableExtensions
cd /d "%~dp0..\.."

if not exist ".venv\Scripts\python.exe" (
  echo ERROR: .venv belum ada. Jalankan modules\scripts\setup.bat dulu.
  exit /b 1
)
if not exist "modules\rust\aterkia_rust.dll" (
  echo ERROR: modules\rust\aterkia_rust.dll tidak ditemukan. Jalankan modules\scripts\setup.bat dulu.
  exit /b 1
)

if not defined ASV_ALLOW_NO_GEOFENCE set "ASV_ALLOW_NO_GEOFENCE=1"
if not defined ASV_AUTOSTART set "ASV_AUTOSTART=1"
if not defined ASV_WS_PORT set "ASV_WS_PORT=8765"
if not defined GCS_FORWARD set "GCS_FORWARD=1"
if not defined GCS_IP set "GCS_IP=127.0.0.1"
if not defined GCS_PORT set "GCS_PORT=14550"
if not defined OMP_NUM_THREADS set "OMP_NUM_THREADS=2"
if not defined OPENBLAS_NUM_THREADS set "OPENBLAS_NUM_THREADS=1"
if not defined ASV_CV_THREADS set "ASV_CV_THREADS=2"
if not defined AUTO_START_NGROK set "AUTO_START_NGROK=1"
if not defined TUNNEL_DOMAIN set "TUNNEL_DOMAIN=gracelyn-inbound-uncontagiously.ngrok-free.dev"
rem ASV_ALLOW_NO_TELEM sengaja TIDAK di-set di sini: mode uji darat tanpa Pixhawk
rem hanya aktif bila user men-set sendiri: set ASV_ALLOW_NO_TELEM=1

if not defined GEOFENCE_POLYGON_ENU (
  if "%ASV_ALLOW_NO_GEOFENCE%"=="1" (
    echo [run] PERINGATAN KERAS: GEOFENCE_POLYGON_ENU kosong; geofence dimatikan.
    echo [run] Isi poligon arena [x,y] ENU di modules\tuning_params.json sebelum bertanding.
  )
)

if defined ASV_ALLOW_NO_TELEM (
  if not "%ASV_ALLOW_NO_TELEM%"=="0" (
    echo [run] PERINGATAN: ASV_ALLOW_NO_TELEM=%ASV_ALLOW_NO_TELEM% - mode uji darat tanpa Pixhawk ^(tanpa Offboard/Arm^).
  )
)

set "STARTED_NGROK=0"

if not "%AUTO_START_NGROK%"=="1" (
  echo [run] AUTO_START_NGROK=%AUTO_START_NGROK%: ngrok tidak dijalankan otomatis.
  goto :run_python
)

if "%TUNNEL_DOMAIN%"=="" (
  echo [WARN] TUNNEL_DOMAIN kosong; lanjut tanpa tunnel.
  goto :run_python
)

tasklist /fi "imagename eq ngrok.exe" 2>nul | find /i "ngrok.exe" >nul
if not errorlevel 1 (
  echo [run] ngrok sudah aktif; melewati auto-start agar tidak bentrok.
  goto :run_python
)

where ngrok >nul 2>&1
if errorlevel 1 (
  echo [WARN] ngrok tidak ditemukan di PATH; lanjut tanpa tunnel.
  goto :run_python
)

rem ngrok v3.39+ mendukung --url; versi lama hanya --domain.
ngrok http --help 2>&1 | findstr /c:"--url" >nul
if errorlevel 1 (
  set "NGROK_DOMAIN_FLAG=--domain=%TUNNEL_DOMAIN%"
) else (
  set "NGROK_DOMAIN_FLAG=--url=https://%TUNNEL_DOMAIN%"
)

rem 127.0.0.1 eksplisit: hindari resolusi IPv6 (::1) di Windows.
start "ATERKIA_NGROK" /min cmd /c "ngrok http http://127.0.0.1:%ASV_WS_PORT% %NGROK_DOMAIN_FLAG% --log=%TEMP%\aterkia_ngrok.log"
set "STARTED_NGROK=1"
echo [run] ngrok dimulai ke http://127.0.0.1:%ASV_WS_PORT% ^(log: %TEMP%\aterkia_ngrok.log^).
timeout /t 2 /nobreak >nul

:run_python
echo [run] Menjalankan main.py ^(Ctrl+C = thrust 0 + disarm^)...
.venv\Scripts\python.exe main.py
set "PY_RC=%ERRORLEVEL%"

if "%STARTED_NGROK%"=="1" (
  taskkill /fi "WINDOWTITLE eq ATERKIA_NGROK*" /t /f >nul 2>&1
)
exit /b %PY_RC%
