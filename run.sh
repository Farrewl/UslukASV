#!/usr/bin/env bash
# Wrapper root: teruskan ke launcher kanonis (modules/scripts/run.sh).
# Pakai dari mana pun:  ./run.sh   (CachyOS / Arch / Ubuntu)
set -euo pipefail
exec "$(dirname "$0")/modules/scripts/run.sh" "$@"
