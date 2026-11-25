#!/usr/bin/env bash
# Satu kali setup: dependency Python + build core Rust.
set -e
cd "$(dirname "$0")"

if ! command -v cargo >/dev/null 2>&1; then
  echo "ERROR: cargo (Rust) belum terpasang. Install: https://rustup.rs"
  exit 1
fi

python3 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt

echo "Build core Rust..."
cargo build --release --manifest-path rust/Cargo.toml
cp rust/target/release/libaterkia_rust.so rust/

echo "SETUP SELESAI. Jalankan: ./run.sh"
