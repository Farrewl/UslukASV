@echo off
setlocal EnableExtensions
cd /d "%~dp0"

echo ============================================
echo  ATERKIA ASV - Setup Windows (NUC x64)
echo ============================================

set "PY="
where python >nul 2>&1
if not errorlevel 1 set "PY=python"
if not defined PY (
  where py >nul 2>&1
  if not errorlevel 1 set "PY=py -3"
)
if not defined PY (
  echo ERROR: Python tidak ditemukan di PATH.
  echo Install Python 3.11/3.12 64-bit dari python.org, centang "Add python.exe to PATH".
  exit /b 1
)

%PY% -c "import sys; raise SystemExit(0 if sys.version_info >= (3,10) else 1)"
if errorlevel 1 (
  echo ERROR: Python 3.10+ diperlukan. Versi sekarang:
  %PY% -V
  exit /b 1
)

where cargo >nul 2>&1
if errorlevel 1 (
  echo ERROR: cargo ^(Rust^) belum terpasang. Install dari https://rustup.rs
  echo Toolchain yang dipakai: x86_64-pc-windows-msvc
  exit /b 1
)

if not exist ".venv\Scripts\python.exe" (
  echo Membuat .venv...
  %PY% -m venv .venv
  if errorlevel 1 (
    echo ERROR: gagal membuat .venv
    exit /b 1
  )
)

.venv\Scripts\python.exe -m pip install --upgrade pip
if errorlevel 1 (
  echo ERROR: gagal upgrade pip
  exit /b 1
)
.venv\Scripts\python.exe -m pip install -r requirements.txt
if errorlevel 1 (
  echo ERROR: gagal install requirements.txt
  exit /b 1
)

echo Build core Rust ^(release, target-cpu=native^)...
set "RUSTFLAGS=-C target-cpu=native"
cargo build --release --manifest-path modules\rust\Cargo.toml
if errorlevel 1 (
  echo.
  echo ERROR: build Rust gagal.
  echo Pastikan "Visual Studio Build Tools" terpasang dengan workload
  echo "Desktop development with C++" ^(menyediakan linker MSVC link.exe^).
  echo Setelah itu buka Command Prompt baru dan jalankan setup.bat lagi.
  exit /b 1
)

if not exist "modules\rust\target\release\aterkia_rust.dll" (
  echo ERROR: modules\rust\target\release\aterkia_rust.dll tidak ditemukan setelah build.
  exit /b 1
)
copy /y "modules\rust\target\release\aterkia_rust.dll" "modules\rust\aterkia_rust.dll" >nul
if errorlevel 1 (
  echo ERROR: gagal menyalin aterkia_rust.dll ke modules\rust\
  exit /b 1
)

echo Verifikasi ABI Rust...
.venv\Scripts\python.exe -c "from modules import rust_core as rc; assert rc.AVAILABLE; p=rc.PID(kp=1.0,ki=0.0,kd=0.05,output_limit=0.8); e=rc.EKF(init_heading=0.0); p.update(0.1,0.033); e.predict(0.1,0.033); print('OK:', rc.LIB_PATH)"
if errorlevel 1 (
  echo ERROR: verifikasi ABI Rust gagal.
  exit /b 1
)

echo.
echo SETUP SELESAI. Jalankan: run.bat
exit /b 0
