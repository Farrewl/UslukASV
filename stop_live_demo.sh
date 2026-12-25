#!/usr/bin/env bash
# stop_live_demo.sh - hentikan stack run_live_demo.sh dengan urutan aman.
set -uo pipefail
PIDDIR="${PIDDIR:-/tmp/asv_demo}"

stop_pid() {
  local name="$1" pid="$2" tries="${3:-20}"
  [ -n "$pid" ] || return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kill -TERM "$pid" 2>/dev/null || true
  for _ in $(seq 1 "$tries"); do
    kill -0 "$pid" 2>/dev/null || { echo "  $name berhenti"; return 0; }
    sleep 0.2
  done
  kill -KILL "$pid" 2>/dev/null || true
  sleep 0.3
  kill -0 "$pid" 2>/dev/null || echo "  $name berhenti (KILL)"
}

read_pid() { [ -s "$PIDDIR/$1.pid" ] && cat "$PIDDIR/$1.pid" || true; }

echo "hentikan demo ASV..."
# urutan: misi dulu supaya disarm/netral, lalu kamera, bridge, PX4, Gazebo
systemctl --user stop asv_live_usluk 2>/dev/null || true
stop_pid usluk "$(read_pid usluk)" 50
systemctl --user stop asv_live_cam2 2>/dev/null || true
stop_pid cam2 "$(read_pid cam2)" 25
systemctl --user stop asv_live_cam 2>/dev/null || true
stop_pid ngrok "$(read_pid ngrok)" 15
stop_pid cam "$(read_pid cam)" 25
stop_pid bridge "$(read_pid bridge)" 15
stop_pid px4 "$(read_pid px4)" 25
stop_pid gz "$(read_pid gz)" 25

leftover="$(ps -eo pid,args | grep -E "gz sim -s -r $HOME/asv_sim/worlds/(kki_arena_b|asv_water)\.sdf|/bin/px4 -d|asv_sim/px4_thruster_bridge\.py|run_cam_bridge\.sh|gz_cam_bridge\.py|main\.py --cam /dev/video10" | grep -v grep || true)"
if [ -n "$leftover" ]; then
  echo "WARN proses tersisa:"; echo "$leftover"
else
  echo "BERSIH: tidak ada proses demo tersisa"
fi
rm -f "$PIDDIR"/*.pid
rmdir "$PIDDIR" 2>/dev/null || true
