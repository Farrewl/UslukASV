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
if not defined ASV_AUTOSTART set "ASV_AUTOSTART=0"
if not defined ASV_WS_PORT set "ASV_WS_PORT=8765"
if not defined GCS_FORWARD set "GCS_FORWARD=1"
if not defined GCS_IP set "GCS_IP=127.0.0.1"
if not defined GCS_PORT set "GCS_PORT=14550"
if not defined OMP_NUM_THREADS set "OMP_NUM_THREADS=2"
if not defined OPENBLAS_NUM_THREADS set "OPENBLAS_NUM_THREADS=1"
if not defined ASV_CV_THREADS set "ASV_CV_THREADS=2"
if not defined AUTO_START_NGROK set "AUTO_START_NGROK=0"
if not defined TUNNEL_DOMAIN set "TUNNEL_DOMAIN=gracelyn-inbound-uncontagiously.ngrok-free.dev"

if not defined GEOFENCE_POLYGON_ENU (
  if "%ASV_ALLOW_NO_GEOFENCE%"=="1" (
    echo [run] PERINGATAN KERAS: GEOFENCE_POLYGON_ENU kosong; geofence dimatikan.
    echo [run] Isi poligon arena [x,y] ENU di modules\tuning_params.json sebelum bertanding.
  )
)

if not "%AUTO_START_NGROK%"=="1" (
  echo [run] ngrok eksternal aktif ^(AUTO_START_NGROK=0^). Pastikan mengarah ke http://localhost:%ASV_WS_PORT%.
  goto :run_python
)

if "%TUNNEL_DOMAIN%"=="" (
  echo [WARN] TUNNEL_DOMAIN kosong; lewati ngrok.
  goto :run_python
)
where ngrok >nul 2>&1
if errorlevel 1 (
  echo [WARN] ngrok tidak ditemukan; lanjut tanpa tunnel.
  goto :run_python
)

ngrok http --help 2>&1 | findstr /c:"--url" >nul
if errorlevel 1 (
  set "NGROK_ARGS=http --domain=%TUNNEL_DOMAIN%"
) else (
  set "NGROK_ARGS=http --url=https://%TUNNEL_DOMAIN%"
)
start "ATERKIA_NGROK" /min cmd /c "ngrok %NGROK_ARGS% %ASV_WS_PORT% > ""%TEMP%\aterkia_ngrok.log"" 2>&1"
echo [run] ngrok dijalankan ^(log: %TEMP%\aterkia_ngrok.log^)

:run_python
echo [run] Menjalankan main.py ^(Ctrl+C = thrust 0 + disarm^)...
.venv\Scripts\python.exe main.py
set "PY_RC=%ERRORLEVEL%"

if "%AUTO_START_NGROK%"=="1" (
  taskkill /fi "WINDOWTITLE eq ATERKIA_NGROK*" /t /f >nul 2>&1
)
exit /b %PY_RC%
