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
  echo Install Python 3.10+ 64-bit dari python.org, centang "Add python.exe to PATH".
  exit /b 1
)

%PY% -c "import sys; raise SystemExit(0 if sys.version_info >= (3,10) else 1)"
if errorlevel 1 (
  echo ERROR: Python 3.10+ diperlukan.
  exit /b 1
)

where cargo >nul 2>&1
if errorlevel 1 (
  echo ERROR: cargo ^(Rust^) belum terpasang. Install dari https://rustup.rs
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
  exit /b 1
)

set "DLL_SRC=modules\rust\target\release\aterkia_rust.dll"
if not exist "%DLL_SRC%" set "DLL_SRC=modules\rust\target\release\libaterkia_rust.dll"
if not exist "%DLL_SRC%" (
  echo ERROR: aterkia_rust.dll tidak ditemukan setelah build.
  exit /b 1
)
copy /y "%DLL_SRC%" "modules\rust\aterkia_rust.dll" >nul
if errorlevel 1 (
  echo ERROR: gagal menyalin aterkia_rust.dll ke modules\rust\
  exit /b 1
)

echo Verifikasi ABI Rust...
.venv\Scripts\python.exe modules\scripts\cek.py rust
if errorlevel 1 (
  echo ERROR: verifikasi ABI Rust gagal.
  exit /b 1
)

echo.
echo SETUP SELESAI. Jalankan: run.bat
exit /b 0
