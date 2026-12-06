@echo off
rem Setup NUC Windows: dependency Python + build core Rust. Jalankan sekali.
setlocal
cd /d "%~dp0"

where python >nul 2>&1
if errorlevel 1 (
    echo ERROR: python tidak ditemukan di PATH. Install Python 3.10+ dulu.
    exit /b 1
)
python -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)"
if errorlevel 1 (
    echo ERROR: Python 3.10+ diperlukan.
    exit /b 1
)
where cargo >nul 2>&1
if errorlevel 1 (
    echo ERROR: cargo ^(Rust^) belum terpasang. Install: https://rustup.rs
    exit /b 1
)

if not exist .venv (
    echo Membuat .venv...
    python -m venv .venv
    if errorlevel 1 exit /b 1
)

call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
if errorlevel 1 exit /b 1
python -m pip install -r requirements.txt
if errorlevel 1 exit /b 1

echo Build core Rust (release)...
cargo build --release --manifest-path rust\Cargo.toml
if errorlevel 1 exit /b 1

rem Hasil MSVC bernama aterkia_rust.dll, toolchain GNU bernama libaterkia_rust.dll
if exist rust\target\release\aterkia_rust.dll (
    copy /Y rust\target\release\aterkia_rust.dll rust\ >nul
) else if exist rust\target\release\libaterkia_rust.dll (
    copy /Y rust\target\release\libaterkia_rust.dll rust\ >nul
) else (
    echo ERROR: hasil build DLL Rust tidak ditemukan di rust\target\release\.
    exit /b 1
)

echo Verifikasi ABI Rust...
python cek.py rust
if errorlevel 1 exit /b 1

echo SETUP SELESAI. Jalankan: run.bat
endlocal
