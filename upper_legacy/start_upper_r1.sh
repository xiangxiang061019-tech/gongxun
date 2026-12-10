#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export UPPER_SERIAL_PORT="${UPPER_SERIAL_PORT:-/dev/ttyS7}"
export UPPER_SERIAL_BAUD="${UPPER_SERIAL_BAUD:-460800}"
export UPPER_BOARD_HOST="${UPPER_BOARD_HOST:-127.0.0.1}"
export PYTHONUTF8=1

if [[ -z "${DISPLAY:-}" && -S /tmp/.X11-unix/X0 ]]; then
    export DISPLAY=:0
fi

exec python3 "$HERE/src/unified_upper.py" \
    --serial-port "$UPPER_SERIAL_PORT" \
    --serial-baud "$UPPER_SERIAL_BAUD" \
    "$@"
