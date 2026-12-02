#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
[ -d .venv ] && . .venv/bin/activate
export GCS_FORWARD="${GCS_FORWARD:-1}"
export GCS_IP="${GCS_IP:-127.0.0.1}"
export GCS_PORT="${GCS_PORT:-14550}"
export ASV_ALLOW_NO_GEOFENCE="${ASV_ALLOW_NO_GEOFENCE:-1}"
exec python3 main.py
