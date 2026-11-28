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

# Cek grup user untuk akses serial (dialout) & kamera (video)
for grp in dialout video; do
  if id -nG "$USER" 2>/dev/null | grep -qw "$grp"; then
    echo "Grup OK: $grp"
  else
    echo "PERINGATAN: user $USER belum di grup $grp. Jalankan: sudo usermod -aG $grp $USER (lalu logout/login)."
  fi
done

# Pastikan aset offline Leaflet tersedia (dashboard tanpa internet)
for f in web/vendor/leaflet.js web/vendor/leaflet.css; do
  if [ -f "$f" ]; then
    echo "Aset offline OK: $f"
  else
    echo "PERINGATAN: $f tidak ditemukan; dashboard akan memakai canvas fallback."
  fi
done

echo "SETUP SELESAI. Jalankan: ./run.sh"
