#!/usr/bin/env bash
# Wrapper root: teruskan ke setup kanonis (modules/scripts/setup.sh).
# Pakai sekali:  ./setup.sh   (CachyOS / Arch / Ubuntu)
set -euo pipefail
exec "$(dirname "$0")/modules/scripts/setup.sh" "$@"
