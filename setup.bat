@echo off
setlocal
cd /d "%~dp0"

where cargo >nul 2>&1
if errorlevel 1 (
    echo ERROR: cargo ^(Rust^) belum terpasang. Install: https://rustup.rs
    exit /b 1
)

python -m venv .venv
if errorlevel 1 exit /b 1

call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
if errorlevel 1 exit /b 1

echo Build core Rust...
cargo build --release --manifest-path rust\Cargo.toml
if errorlevel 1 exit /b 1

copy /Y rust\target\release\aterkia_rust.dll rust\
if errorlevel 1 exit /b 1

echo SETUP SELESAI. Jalankan: run.bat