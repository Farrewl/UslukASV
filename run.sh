#!/usr/bin/env bash
# Jalankan navigasi + tunnel opsional. Python adalah child, bukan exec,
# supaya trap EXIT selalu membersihkan cloudflared.
set -u -o pipefail
cd "$(dirname "$0")"
[ -d .venv ] && . .venv/bin/activate

WS_PORT="${ASV_WS_PORT:-8765}"
TUNNEL_WAIT_S="${TUNNEL_WAIT_S:-10}"
PY_GRACE_S="${PY_GRACE_S:-8}"
CF_LOG="${CF_LOG:-/tmp/cf_tunnel.log}"
CF_PIDFILE="/tmp/asv_cf.pid"
CF_BIN="${CF_BIN:-cloudflared}"
CURL_BIN="${CURL_BIN:-curl}"
GH_API="${GH_API_BASE:-https://api.github.com}/gists"
ASV_CMD="${ASV_CMD:-python3 main.py}"

PY_PID=""
TUNNEL_JOB=""
STOPPED=0

log() { printf '[run] %s\n' "$*"; }

load_env() {
  [ -f .env ] || return 0
  local perm
  perm=$(stat -c %a .env 2>/dev/null || echo "?")
  [ "$perm" = "600" ] || log "PERINGATAN: izin .env $perm (disarankan 600)"
  local line k
  while IFS= read -r line || [ -n "$line" ]; do
    line=${line%$'\r'}
    case "$line" in ''|'#'*) continue ;; esac
    case "$line" in *=*) ;; *) continue ;; esac
    k=${line%%=*}
    case "$k" in ''|*[!A-Za-z0-9_]*) continue ;; esac
    # environment asli menang atas .env
    if [ -n "${!k:-}" ]; then continue; fi
    export "$k=${line#*=}"
  done < .env
}

update_gist() {
  local wss="$1" body code i
  if [ -z "${GIST_ID:-}" ] || [ -z "${GH_TOKEN:-}" ]; then
    log "gist dilewati (GIST_ID/GH_TOKEN kosong)"; return 0
  fi
  body=$(printf '{"files":{"ws.json":{"content":"{\\"ws\\":\\"%s\\"}"}}}' "$wss")
  for i in 1 2; do
    # token lewat stdin (-K -) supaya tidak muncul di ps
    code=$(printf 'header = "Authorization: Bearer %s"\n' "$GH_TOKEN" |
      "$CURL_BIN" -sS -K - --max-time 8 -o /dev/null -w '%{http_code}' \
        -X PATCH -H 'Accept: application/vnd.github+json' \
        -d "$body" "$GH_API/$GIST_ID" 2>/dev/null || true)
    log "gist HTTP ${code:-000} $wss"
    case "$code" in 2*) return 0 ;; esac
    sleep 1
  done
  return 0
}

tunnel_worker() {
  umask 077
  rm -f "$CF_LOG" "$CF_PIDFILE"
  command -v "$CF_BIN" >/dev/null 2>&1 || { log "cloudflared tidak ada, tunnel dilewati"; return 0; }
  "$CF_BIN" tunnel --no-autoupdate --url "http://localhost:${WS_PORT}" \
    --logfile "$CF_LOG" >/dev/null 2>&1 &
  echo $! > "$CF_PIDFILE"
  local url="" i
  for i in $(seq 1 $((TUNNEL_WAIT_S * 2))); do
    url=$(grep -aoE 'https://[A-Za-z0-9-]+\.trycloudflare\.com' "$CF_LOG" 2>/dev/null |
      grep -v 'api\.trycloudflare\.com' | head -n1 || true)
    if [ -n "$url" ]; then break; fi
    sleep 0.5
  done
  if [ -z "$url" ]; then
    log "URL tunnel tidak ditemukan dalam ${TUNNEL_WAIT_S}s"
    return 0
  fi
  log "tunnel ${url/https:\/\//wss://}"
  update_gist "${url/https:\/\//wss://}"
  wait
}

stop_tunnel() {
  if [ "$STOPPED" = 1 ]; then return 0; fi
  STOPPED=1
  local pid="" i
  if [ -f "$CF_PIDFILE" ]; then pid=$(cat "$CF_PIDFILE" 2>/dev/null || true); fi
  if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
    kill -TERM "$pid" 2>/dev/null || true
    for i in $(seq 1 20); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL "$pid" 2>/dev/null || true
  fi
  rm -f "$CF_PIDFILE"
  if [ -n "$TUNNEL_JOB" ]; then kill "$TUNNEL_JOB" 2>/dev/null || true; fi
}

cleanup() {
  if [ -n "$PY_PID" ] && kill -0 "$PY_PID" 2>/dev/null; then
    kill -TERM "$PY_PID" 2>/dev/null || true
    local i
    for i in $(seq 1 $((PY_GRACE_S * 10))); do
      kill -0 "$PY_PID" 2>/dev/null || break
      sleep 0.1
    done
    kill -KILL "$PY_PID" 2>/dev/null || true
  fi
  stop_tunnel
}

trap cleanup EXIT
trap 'kill -INT "$PY_PID" 2>/dev/null || true' INT
trap 'kill -TERM "$PY_PID" 2>/dev/null || true' TERM

load_env

export GCS_FORWARD="${GCS_FORWARD:-1}"
export GCS_IP="${GCS_IP:-127.0.0.1}"
export GCS_PORT="${GCS_PORT:-14550}"
export ASV_ALLOW_NO_GEOFENCE="${ASV_ALLOW_NO_GEOFENCE:-1}"

# tunnel & gist di latar belakang: gagal internet tidak boleh menahan start
( tunnel_worker || true ) &
TUNNEL_JOB=$!

bash -c "$ASV_CMD" &
PY_PID=$!

# tunggu python; trap INT/TERM sudah meneruskan sinyal ke child
RC=0
while kill -0 "$PY_PID" 2>/dev/null; do
  wait "$PY_PID" 2>/dev/null
  RC=$?
done

stop_tunnel
exit "$RC"
