#!/usr/bin/env bash
# Jalankan ASV di Linux (CachyOS/Arch). Python = proses utama; ngrok opsional.
set -euo pipefail
cd "$(dirname "$0")/../.."

PY=.venv/bin/python3
LIB=modules/rust/libaterkia_rust.so

if [ ! -x "$PY" ]; then
  echo "ERROR: .venv belum ada. Jalankan ./modules/scripts/setup.sh dulu." >&2
  exit 1
fi
if [ ! -f "$LIB" ]; then
  echo "ERROR: $LIB tidak ditemukan. Jalankan ./modules/scripts/setup.sh dulu." >&2
  exit 1
fi

# Default aman; nilai yang sudah di-set user di terminal tidak ditimpa.
export ASV_ALLOW_NO_GEOFENCE="${ASV_ALLOW_NO_GEOFENCE:-1}"
export ASV_AUTOSTART="${ASV_AUTOSTART:-0}"
export ASV_WS_PORT="${ASV_WS_PORT:-8765}"
export GCS_FORWARD="${GCS_FORWARD:-1}"
export GCS_IP="${GCS_IP:-127.0.0.1}"
export GCS_PORT="${GCS_PORT:-14550}"
# ASV_CAMERA / ASV_MAVLINK / ASV_BAUD dibaca langsung oleh modules/config.py.
# Batasi thread BLAS/OpenMP supaya CPU tetap longgar untuk thread kontrol 30 Hz.
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-2}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export ASV_CV_THREADS="${ASV_CV_THREADS:-2}"
TUNNEL_DOMAIN="${TUNNEL_DOMAIN:-gracelyn-inbound-uncontagiously.ngrok-free.dev}"
# Di Linux default 1 (auto-start bila belum ada ngrok jalan); Windows default 0.
AUTO_START_NGROK="${AUTO_START_NGROK:-1}"

if [ -z "${GEOFENCE_POLYGON_ENU:-}" ] && [ "$ASV_ALLOW_NO_GEOFENCE" = "1" ]; then
  echo "[run] PERINGATAN KERAS: GEOFENCE_POLYGON_ENU kosong; geofence dimatikan (ASV_ALLOW_NO_GEOFENCE=1)." >&2
  echo "[run] Isi poligon arena [x,y] ENU untuk kebutuhan TSI sebelum bertanding." >&2
fi

PY_GRACE_S="${PY_GRACE_S:-8}"
NGROK_LOG=/tmp/aterkia_ngrok.log
PY_PID=""
NGROK_PID=""

cleanup() {
  local code=$?
  trap - EXIT INT TERM
  # 1) hentikan Python dulu agar sempat kirim thrust 0 + disarm
  if [ -n "$PY_PID" ] && kill -0 "$PY_PID" 2>/dev/null; then
    kill -TERM "$PY_PID" 2>/dev/null || true
    local i=0
    while kill -0 "$PY_PID" 2>/dev/null && [ "$i" -lt "$PY_GRACE_S" ]; do
      sleep 1; i=$((i + 1))
    done
    kill -KILL "$PY_PID" 2>/dev/null || true
    wait "$PY_PID" 2>/dev/null || true
  fi
  # 2) baru matikan ngrok
  if [ -n "$NGROK_PID" ] && kill -0 "$NGROK_PID" 2>/dev/null; then
    kill -TERM "$NGROK_PID" 2>/dev/null || true
    sleep 1
    kill -KILL "$NGROK_PID" 2>/dev/null || true
    wait "$NGROK_PID" 2>/dev/null || true
  fi
  exit "$code"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# --- ngrok static domain (opsional) ---
if [ "$AUTO_START_NGROK" != "1" ]; then
  echo "[run] ngrok eksternal aktif (AUTO_START_NGROK=$AUTO_START_NGROK). Pastikan mengarah ke http://localhost:${ASV_WS_PORT}."
elif [ -z "$TUNNEL_DOMAIN" ]; then
  echo "[WARN] TUNNEL_DOMAIN kosong; dashboard hanya bisa diakses dari LAN (http://<IP-NUC>:8080)."
elif pgrep -x ngrok >/dev/null 2>&1; then
  echo "[run] ngrok sudah berjalan, lewati auto-start."
elif ! command -v ngrok >/dev/null 2>&1; then
  echo "[WARN] TUNNEL_DOMAIN diisi tetapi ngrok belum terpasang; lanjut tanpa tunnel."
else
  # Deteksi flag CLI: versi baru pakai --url, versi lama --domain.
  if ngrok http --help 2>&1 | grep -q -- '--url'; then
    NGROK_ARGS=(http "--url=https://${TUNNEL_DOMAIN}")
  else
    NGROK_ARGS=(http "--domain=${TUNNEL_DOMAIN}")
  fi
  ngrok "${NGROK_ARGS[@]}" "$ASV_WS_PORT" >"$NGROK_LOG" 2>&1 &
  NGROK_PID=$!
  echo "[run] ngrok dimulai (pid $NGROK_PID), log: $NGROK_LOG"
fi

# Jalankan Python sebagai child (bukan exec) agar trap cleanup selalu berjalan.
# ASV_CMD bisa di-override untuk uji tanpa perangkat (mis. ASV_CMD="sleep 5").
ASV_CMD="${ASV_CMD:-$PY main.py}"
bash -c "$ASV_CMD" &
PY_PID=$!
PY_RC=0
wait "$PY_PID" || PY_RC=$?
exit "$PY_RC"
