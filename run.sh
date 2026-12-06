#!/usr/bin/env bash
# Jalankan ASV (lokal/LAN). Python pegang Ctrl+C untuk _cleanup().
set -euo pipefail
cd "$(dirname "$0")"

PY=.venv/bin/python3
LIB=rust/libaterkia_rust.so

if [ ! -x "$PY" ]; then
  echo "ERROR: .venv belum ada. Jalankan ./setup.sh dulu." >&2
  exit 1
fi
if [ ! -f "$LIB" ]; then
  echo "ERROR: $LIB tidak ditemukan. Jalankan ./setup.sh dulu." >&2
  exit 1
fi

# Default aman; nilai yang sudah di-set user di terminal tidak ditimpa.
export ASV_ALLOW_NO_GEOFENCE="${ASV_ALLOW_NO_GEOFENCE:-1}"
export ASV_AUTOSTART="${ASV_AUTOSTART:-0}"
export GCS_FORWARD="${GCS_FORWARD:-1}"
export GCS_IP="${GCS_IP:-127.0.0.1}"
export GCS_PORT="${GCS_PORT:-14550}"

if [ -z "${GEOFENCE_POLYGON_ENU:-}" ] && [ "$ASV_ALLOW_NO_GEOFENCE" = "1" ]; then
  echo "[run] PERINGATAN KERAS: GEOFENCE_POLYGON_ENU kosong; geofence dimatikan (ASV_ALLOW_NO_GEOFENCE=1)." >&2
  echo "[run] Isi poligon arena [x,y] ENU untuk kebutuhan TSI sebelum bertanding." >&2
fi

"$PY" main.py
