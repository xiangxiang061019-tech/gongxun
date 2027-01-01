#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")/.." && pwd -P)"
source "$root/deploy/env.bash"
prefix="$root/03ros2_ws/install"
source "$prefix/local_setup.bash"
case "$1" in
    core) exec "$prefix/lib/r1_mission/core" ;;
    ui) exec "$prefix/lib/r1_ui/console" ;;
    kiosk)
        export XDG_RUNTIME_DIR="/run/user/$(id -u)"
        exec "$prefix/lib/r1_ui/kiosk_screen" ;;
    *) exit 64 ;;
esac
