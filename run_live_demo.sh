#!/usr/bin/env bash
# run_live_demo.sh - stack demo live headless: Gazebo + PX4 SITL + bridge + kamera + web.
# Pemakaian: ./run_live_demo.sh [kki_arena_b.sdf|asv_water.sdf]
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ASV_ROOT="${ASV_ROOT:-$HOME/asv_sim}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot/build/px4_sitl_default}"
PIDDIR="${PIDDIR:-/tmp/asv_demo}"
WORLD_FILE="${1:-kki_arena_b.sdf}"
WORLD_PATH="$ASV_ROOT/worlds/$WORLD_FILE"
WORLD_NAME="${WORLD_FILE%.sdf}"
PY="$HERE/.venv/bin/python"
CAM_DEV="${CAM_DEV:-/dev/video10}"
CAM2_DEV="${CAM2_DEV:-/dev/video11}"
CAM2_FIFO="${CAM2_FIFO:-/tmp/asv_cam2.raw}"
CAM2_ENABLE=0
[ -e "$CAM2_DEV" ] && CAM2_ENABLE=1
# Di distrobox: gz/PX4/bridge di container, main+cam+ffmpeg di host.
if command -v podman >/dev/null 2>&1 && [ -x /usr/bin/ffmpeg ]; then
  IN_CONTAINER=0
else
  IN_CONTAINER=1
fi
BRIDGE_PY="${BRIDGE_PY:-python3}"
PARAM_PY="${PARAM_PY:-python3}"
LOG="$PIDDIR"
TUNNEL_DOMAIN="${TUNNEL_DOMAIN:-gracelyn-inbound-uncontagiously.ngrok-free.dev}"
ASV_WS_PORT="${ASV_WS_PORT:-8765}"
ENABLE_TUNNEL="${ENABLE_TUNNEL:-1}"

fail() { echo "ERROR: $*" >&2; exit 1; }

[ -f "$WORLD_PATH" ] || fail "world tidak ada: $WORLD_PATH"
[ -x "$PY" ] || fail ".venv belum siap; jalankan ./setup.sh"
[ -x "$PX4_DIR/bin/px4" ] || fail "PX4 SITL tidak ada: $PX4_DIR/bin/px4"
[ -e "$CAM_DEV" ] || fail "kamera $CAM_DEV tidak ada (modprobe v4l2loopback dulu)"
command -v gz >/dev/null || fail "gz tidak ada di PATH host"
[ -x "$ASV_ROOT/run_cam_bridge.sh" ] || fail "run_cam_bridge.sh tidak ada"
[ -f "$ASV_ROOT/px4_thruster_bridge.py" ] || fail "px4_thruster_bridge.py tidak ada"
if [ -s "$PIDDIR/usluk.pid" ] && kill -0 "$(cat "$PIDDIR/usluk.pid")" 2>/dev/null; then
  fail "demo sudah berjalan; jalankan ./stop_live_demo.sh dulu"
fi

mkdir -p "$PIDDIR"
rm -f "$PIDDIR"/*.pid "$LOG"/*.log

export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH="$ASV_ROOT/models"

setsid gz sim -s -r "$WORLD_PATH" >"$LOG/gz.log" 2>&1 </dev/null &
echo $! >"$PIDDIR/gz.pid"
for _ in $(seq 1 40); do
  if timeout 3 gz service -l 2>/dev/null | grep -q "/world/$WORLD_NAME/control"; then break; fi
  sleep 1
done
sleep 3

(
  cd "$PX4_DIR"
  setsid env PX4_SYS_AUTOSTART=4009 PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$WORLD_NAME" \
    PX4_GZ_MODEL_NAME=aterkia_asv HEADLESS=1 GZ_IP=127.0.0.1 \
    GZ_SIM_RESOURCE_PATH="$ASV_ROOT/models" PATH="$PWD/bin:$PATH" \
    ./bin/px4 -d >"$LOG/px4.log" 2>&1 </dev/null &
  echo $! >"$PIDDIR/px4.pid"
)
sleep 3

setsid env GZ_IP=127.0.0.1 GZ_SIM_RESOURCE_PATH="$ASV_ROOT/models" \
  "$BRIDGE_PY" "$ASV_ROOT/px4_thruster_bridge.py" >"$LOG/bridge.log" 2>&1 </dev/null &
echo $! >"$PIDDIR/bridge.pid"
sleep 1

"$PARAM_PY" "$ASV_ROOT/px4_set_params.py" >"$LOG/params.log" 2>&1 || true
"$PARAM_PY" - >"$LOG/params_extra.log" 2>&1 <<'PY' || true
import time
from pymavlink import mavutil
m = mavutil.mavlink_connection('udpin:0.0.0.0:14540', source_system=241)
if m.wait_heartbeat(timeout=10) is None:
    print('EXTRA_OK False (no heartbeat)'); raise SystemExit(1)
def setp(name, val):
    for _ in range(3):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(),
                             float(val), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        end = time.time() + 1.5
        while time.time() < end:
            r = m.recv_match(type='PARAM_VALUE', blocking=False)
            if r and r.param_id.strip('\x00') == name:
                print('extra', name, round(r.param_value, 4))
                return abs(r.param_value - float(val)) < 1e-3
            time.sleep(0.01)
    return False
ok = setp('RD_WHEEL_TRACK', 0.355) and setp('RO_MAX_THR_SPEED', 2.0)
print('EXTRA_OK', ok)
raise SystemExit(0 if ok else 1)
PY

if [ "$IN_CONTAINER" = "0" ]; then
  setsid /bin/bash "$ASV_ROOT/run_cam_bridge.sh" >"$LOG/cam.log" 2>&1 </dev/null &
  echo $! >"$PIDDIR/cam.pid"
  if [ "$CAM2_ENABLE" = "1" ]; then
    setsid env DEV="$CAM2_DEV" FIFO="$CAM2_FIFO" TOPIC=/asv/cam2 FPS=10 WIDTH=640 HEIGHT=480 \
      /bin/bash "$ASV_ROOT/run_cam_bridge.sh" >"$LOG/cam2.log" 2>&1 </dev/null &
    echo $! >"$PIDDIR/cam2.pid"
  else
    echo "[WARN] $CAM2_DEV tidak ada; CAM 2 dinonaktifkan" >&2
  fi
else
  systemctl --user stop asv_live_cam 2>/dev/null || true
  systemctl --user reset-failed asv_live_cam 2>/dev/null || true
  systemd-run --user --unit=asv_live_cam --collect \
    --property=StandardOutput=append:"$LOG/cam.log" \
    --property=StandardError=append:"$LOG/cam.log" \
    /bin/bash "$ASV_ROOT/run_cam_bridge.sh" >/dev/null
  sleep 1
  systemctl --user show -p MainPID --value asv_live_cam >"$PIDDIR/cam.pid" 2>/dev/null || true
  if [ "$CAM2_ENABLE" = "1" ]; then
    systemctl --user stop asv_live_cam2 2>/dev/null || true
    systemctl --user reset-failed asv_live_cam2 2>/dev/null || true
    systemd-run --user --unit=asv_live_cam2 --collect \
      --setenv=DEV="$CAM2_DEV" --setenv=FIFO="$CAM2_FIFO" \
      --setenv=TOPIC=/asv/cam2 --setenv=FPS=10 --setenv=WIDTH=640 --setenv=HEIGHT=480 \
      --property=StandardOutput=append:"$LOG/cam2.log" \
      --property=StandardError=append:"$LOG/cam2.log" \
      /bin/bash "$ASV_ROOT/run_cam_bridge.sh" >/dev/null
    sleep 1
    systemctl --user show -p MainPID --value asv_live_cam2 >"$PIDDIR/cam2.pid" 2>/dev/null || true
  fi
fi
sleep 3

if [ "$IN_CONTAINER" = "0" ]; then
  (
    cd "$HERE"
    setsid env ASV_ACTUATION_MODE=manual ASV_TRACK=B PYTHONUNBUFFERED=1 \
      ASV_CAMERA2="$CAM2_DEV" OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 ASV_CV_THREADS=2 \
      "$PY" main.py --cam "$CAM_DEV" --mavlink udpin:0.0.0.0:14540 \
      >"$LOG/usluk.log" 2>&1 </dev/null &
    echo $! >"$PIDDIR/usluk.pid"
  )
else
  systemctl --user stop asv_live_usluk 2>/dev/null || true
  systemctl --user reset-failed asv_live_usluk 2>/dev/null || true
  systemd-run --user --unit=asv_live_usluk --collect \
    --property=WorkingDirectory="$HERE" \
    --setenv=ASV_ACTUATION_MODE=manual --setenv=ASV_TRACK=B \
    --setenv=ASV_CAMERA2="$CAM2_DEV" \
    --setenv=PYTHONUNBUFFERED=1 --setenv=OMP_NUM_THREADS=2 \
    --setenv=OPENBLAS_NUM_THREADS=1 --setenv=ASV_CV_THREADS=2 \
    --property=StandardOutput=append:"$LOG/usluk.log" \
    --property=StandardError=append:"$LOG/usluk.log" \
    /bin/bash -c 'cd "$1" && exec .venv/bin/python main.py --cam "$2" --mavlink udpin:0.0.0.0:14540' \
    _ "$HERE" "$CAM_DEV" >/dev/null
  sleep 1
  systemctl --user show -p MainPID --value asv_live_usluk >"$PIDDIR/usluk.pid" 2>/dev/null || true
fi

for _ in $(seq 1 25); do
  if curl -fsS --max-time 1 http://127.0.0.1:8080/ >/dev/null 2>&1; then break; fi
  sleep 1
done

TUNNEL_UP=0
if [ "$ENABLE_TUNNEL" != "0" ] && [ -n "$TUNNEL_DOMAIN" ]; then
  if ! command -v ngrok >/dev/null 2>&1; then
    echo "[WARN] ngrok tidak ada; demo lokal tetap jalan" >&2
  elif pgrep -x ngrok >/dev/null 2>&1; then
    echo "[WARN] ngrok sudah berjalan; tidak start instance kedua" >&2
  else
    TUNNEL_ARGS=(http "http://127.0.0.1:$ASV_WS_PORT")
    if ngrok http --help 2>&1 | grep -q -- '--url='; then
      TUNNEL_ARGS+=("--url=https://$TUNNEL_DOMAIN")
    else
      TUNNEL_ARGS+=("--domain=$TUNNEL_DOMAIN")
    fi
    setsid ngrok "${TUNNEL_ARGS[@]}" --log=/tmp/aterkia_ngrok.log       </dev/null >/dev/null 2>&1 &
    echo $! >"$PIDDIR/ngrok.pid"
    sleep 2
    if kill -0 "$(cat "$PIDDIR/ngrok.pid")" 2>/dev/null; then
      TUNNEL_UP=1
    else
      rm -f "$PIDDIR/ngrok.pid"
      echo "[WARN] tunnel tidak aktif (cek authtoken/domain); demo lokal tetap jalan" >&2
    fi
  fi
fi

echo "demo live siap (world=$WORLD_NAME)"
echo "  dashboard : http://127.0.0.1:8080"
echo "  websocket : ws://127.0.0.1:8765"
if [ "$TUNNEL_UP" = "1" ]; then
  echo "  tunnel    : https://$TUNNEL_DOMAIN"
fi
echo "  log       : $LOG"
echo "  stop      : $HERE/stop_live_demo.sh"
