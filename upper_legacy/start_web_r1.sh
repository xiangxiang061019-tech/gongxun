#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# R1 uses its system Python packages (Tk, pyserial, SciPy). Do not point a
# Linux process at the Windows PyInstaller package cache under _packages.
export PYTHONPATH="$HERE/src${PYTHONPATH:+:$PYTHONPATH}"
exec python3 "$HERE/src/web_debug/server.py" \
  --host 0.0.0.0 \
  --port "${WEB_DEBUG_PORT:-80}" \
  --serial-port "${UPPER_SERIAL_PORT:-/dev/ttyS7}" \
  --baud "${UPPER_SERIAL_BAUD:-460800}" \
  --board-api "${R1_BOARD_API:-http://127.0.0.1:8091/api/v3}" \
  --vision-url "${R1_VISION_URL:-http://127.0.0.1:8090}" \
  "$@"
