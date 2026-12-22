#!/usr/bin/env bash
# Jalankan ASV di Linux.
set -euo pipefail
cd "$(dirname "$0")"

PY=.venv/bin/python
if [ ! -x "$PY" ]; then
  echo "ERROR: .venv belum ada. Jalankan ./setup.sh dulu." >&2
  exit 1
fi
exec "$PY" main.py "$@"
