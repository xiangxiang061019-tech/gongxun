#!/usr/bin/env bash
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

active_hdmi() {
    local desktop display authority outputs line hdmi
    local mode='^(HDMI[^[:space:]]*)[[:space:]]+connected[[:space:]]+(primary[[:space:]]+)?([0-9]+)x([0-9]+)\+([0-9]+)\+([0-9]+)([[:space:]]|$)'
    timeout 2s systemctl --user is-active --quiet graphical-session.target || return 1
    desktop="$(timeout 2s systemctl --user show-environment 2>/dev/null)" || return 1
    display="$(sed -n 's/^DISPLAY=//p' <<<"$desktop")"
    authority="$(sed -n 's/^XAUTHORITY=//p' <<<"$desktop")"
    [[ -n "$display" && -r "$authority" ]] || return 1
    outputs="$(LC_ALL=C DISPLAY="$display" XAUTHORITY="$authority" \
        timeout 2s xrandr --current 2>/dev/null)" || return 1
    while IFS= read -r line; do
        if [[ "$line" =~ $mode ]]; then
            hdmi="${BASH_REMATCH[1]}"
            [[ -z "${R1_SCREEN_OUTPUT:-}" || "$hdmi" == "$R1_SCREEN_OUTPUT" ]] || continue
            printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$display" "$authority" "$hdmi" \
                "${BASH_REMATCH[3]}" "${BASH_REMATCH[4]}" \
                "${BASH_REMATCH[5]}" "${BASH_REMATCH[6]}"
            return 0
        fi
    done <<<"$outputs"
    return 1
}

if [[ "${R1_SCREEN_WAIT_FOR_SESSION:-0}" == 1 ]]; then
    printf 'Waiting for the desktop session and an active HDMI output\n'
    previous=''
    while :; do
        if location="$(active_hdmi)" && [[ -n "$location" && "$location" == "$previous" ]]; then
            IFS=$'\t' read -r DISPLAY XAUTHORITY output \
                R1_SCREEN_WIDTH R1_SCREEN_HEIGHT R1_SCREEN_X R1_SCREEN_Y <<<"$location"
            export DISPLAY XAUTHORITY
            printf 'Starting competition screen on %s: %sx%s+%s+%s\n' "$output" \
                "$R1_SCREEN_WIDTH" "$R1_SCREEN_HEIGHT" "$R1_SCREEN_X" "$R1_SCREEN_Y"
            break
        fi
        previous="${location:-}"
        sleep 1
    done
fi

if [[ -z "${DISPLAY:-}" && -S /tmp/.X11-unix/X0 ]]; then
    export DISPLAY=:0
fi
export PYTHONPATH="$HERE/src${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUTF8=1

exec python3 "$HERE/screen_hmi.py" \
    --port "${UPPER_SERIAL_PORT:-/dev/ttyS7}" \
    --baud "${UPPER_SERIAL_BAUD:-460800}" \
    --vision-url "${R1_VISION_URL:-http://127.0.0.1:8090}" \
    --api-url "${R1_CONTROL_API:-http://127.0.0.1:80}" \
    --kiosk-x "${R1_SCREEN_X:-1024}" \
    --kiosk-y "${R1_SCREEN_Y:-0}" \
    --kiosk-width "${R1_SCREEN_WIDTH:-1024}" \
    --kiosk-height "${R1_SCREEN_HEIGHT:-600}" \
    "$@"
