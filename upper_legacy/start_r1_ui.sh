#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export WEB_DEBUG_PORT="${WEB_DEBUG_PORT:-80}"
export R1_CONTROL_API="${R1_CONTROL_API:-http://127.0.0.1:${WEB_DEBUG_PORT}}"

WEB_READY=0
for _ in $(seq 1 40); do
    if python3 - "$R1_CONTROL_API" <<'PY'
import json, sys, urllib.request
try:
    with urllib.request.urlopen(sys.argv[1] + '/api/health', timeout=0.3) as r:
        raise SystemExit(0 if json.load(r).get('ok') else 1)
except Exception:
    raise SystemExit(1)
PY
    then
        WEB_READY=1
        break
    fi
    sleep 0.1
done

if [[ "$WEB_READY" -ne 1 ]]; then
    echo "R1 Web 服务未就绪：$R1_CONTROL_API" >&2
    echo "检查：systemctl status r1-upper-web.service" >&2
    exit 1
fi

"$HERE/start_screen_r1.sh" "$@"
