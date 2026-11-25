#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
[ -d .venv ] && . .venv/bin/activate
exec python3 main.py
