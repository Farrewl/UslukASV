#!/usr/bin/env bash
# Setup Linux/NUC: dependency Python + build core Rust. Jalankan sekali.
set -euo pipefail
cd "$(dirname "$0")"

PY=python3
command -v "$PY" >/dev/null 2>&1 || {
  echo "ERROR: python3 tidak ditemukan di PATH. Install Python 3.10+ dulu." >&2
  exit 1
}
"$PY" -c 'import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)' || {
  echo "ERROR: Python 3.10+ diperlukan. Versi sekarang: $("$PY" -V 2>&1)" >&2
  exit 1
}
command -v cargo >/dev/null 2>&1 || {
  echo "ERROR: cargo (Rust) belum terpasang. Install: https://rustup.rs" >&2
  exit 1
}

if [ ! -d .venv ]; then
  echo "Membuat .venv..."
  "$PY" -m venv .venv
fi
# shellcheck disable=SC1091
. .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt

# target-cpu=native: build khusus mesin ini (CachyOS/laptop target). Aman karena
# *.so hasil build di-gitignore dan selalu dibangun ulang di tiap mesin.
echo "Build core Rust (release, native)..."
RUSTFLAGS="-C target-cpu=native" cargo build --release --manifest-path modules/rust/Cargo.toml
cp modules/rust/target/release/libaterkia_rust.so modules/rust/

# Akses serial: uucp (Arch/CachyOS) atau dialout (Ubuntu/Debian); kamera: video
for grp in uucp dialout video; do
  if id -nG "$USER" 2>/dev/null | grep -qw "$grp"; then
    echo "Grup OK: $grp"
  elif [ "$grp" = "uucp" ] && id -nG "$USER" 2>/dev/null | grep -qw "dialout"; then
    echo "Grup OK: dialout (menggantikan uucp)"
  else
    echo "PERINGATAN: user $USER belum di grup $grp. Jalankan: sudo usermod -aG $grp $USER (lalu logout/login)."
  fi
done

echo "Verifikasi ABI Rust..."
.venv/bin/python - <<'PY'
from modules import rust_core as rc
assert rc.AVAILABLE, "pustaka Rust tidak ditemukan"
pid = rc.PID(kp=1.0, ki=0.0, kd=0.05, output_limit=0.8)
ekf = rc.EKF(init_heading=0.0)
pid.update(0.1, 0.033)
ekf.predict(0.1, 0.033)
print(f"OK: {rc.LIB_PATH}")
PY

echo "SETUP SELESAI. Jalankan: ./run.sh"
