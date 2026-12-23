#!/usr/bin/env bash
# Jalankan ASV di Linux; argumen CLI diteruskan apa adanya ke main.py.
set -euo pipefail
cd "$(dirname "$0")"

TUNNEL_DOMAIN="${TUNNEL_DOMAIN:-gracelyn-inbound-uncontagiously.ngrok-free.dev}"
ASV_WS_PORT="${ASV_WS_PORT:-8765}"
PY_GRACE_S="${PY_GRACE_S:-8}"

PY=""
NGROK_PID=""
STARTED_NGROK=0
SHUTDOWN=0
CLEANING=0
STOP_PY=0

start_ngrok() {
  if pgrep -x ngrok >/dev/null 2>&1; then
    printf '[tunnel] WARN: ngrok sudah aktif; pakai proses yang ada.\n'
    STARTED_NGROK=0
    return 0
  fi
  if ! command -v ngrok >/dev/null 2>&1; then
    printf '[tunnel] WARN: ngrok tidak terpasang; tunnel dilewati.\n'
    STARTED_NGROK=0
    return 0
  fi
  local flag="--url=https://${TUNNEL_DOMAIN}"
  if ! ngrok http --help 2>&1 | grep -q -- '--url'; then
    flag="--domain=${TUNNEL_DOMAIN}"
  fi
  setsid ngrok http "$flag" "http://127.0.0.1:${ASV_WS_PORT}" \
    --log=/tmp/aterkia_ngrok.log </dev/null >/dev/null 2>&1 &
  NGROK_PID=$!
  STARTED_NGROK=1
  printf '[tunnel] wss://%s\n' "$TUNNEL_DOMAIN"
}

forward_stop() {
  if [ "$SHUTDOWN" -eq 0 ]; then
    SHUTDOWN=1
    if [ -n "$PY" ] && kill -0 "$PY" 2>/dev/null; then
      STOP_PY=1
      kill -TERM "$PY" 2>/dev/null || true
    fi
  fi
}

cleanup() {
  if [ "$CLEANING" -eq 1 ]; then
    return 0
  fi
  CLEANING=1
  trap - EXIT INT TERM

  if [ -n "$PY" ] && kill -0 "$PY" 2>/dev/null; then
    [ "$STOP_PY" -eq 0 ] && kill -TERM "$PY" 2>/dev/null || true
    local waited=0
    local ticks=$((PY_GRACE_S * 10))
    while kill -0 "$PY" 2>/dev/null && [ "$waited" -lt "$ticks" ]; do
      sleep 0.1
      waited=$((waited + 1))
    done
    if kill -0 "$PY" 2>/dev/null; then
      kill -KILL "$PY" 2>/dev/null || true
    fi
    wait "$PY" 2>/dev/null || true
  fi

  if [ "$STARTED_NGROK" -eq 1 ] && [ -n "$NGROK_PID" ] && kill -0 "$NGROK_PID" 2>/dev/null; then
    kill -TERM "$NGROK_PID" 2>/dev/null || true
    local i
    for i in $(seq 1 20); do
      kill -0 "$NGROK_PID" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "$NGROK_PID" 2>/dev/null; then
      kill -KILL "$NGROK_PID" 2>/dev/null || true
    fi
    wait "$NGROK_PID" 2>/dev/null || true
  fi
}

trap cleanup EXIT
trap forward_stop INT TERM

if [ -z "${ASV_CMD:-}" ]; then
  if [ ! -x .venv/bin/python ]; then
    echo "ERROR: .venv belum ada. Jalankan ./setup.sh dulu." >&2
    exit 1
  fi
  ASV_CMD=".venv/bin/python main.py"
fi

start_ngrok
$ASV_CMD "$@" &
PY=$!

rc=0
while kill -0 "$PY" 2>/dev/null; do
  wait "$PY" && rc=0 || rc=$?
done

exit "$rc"
