#!/usr/bin/env bash
# Single workspace. No device access, package downloads, or service changes.
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")" && pwd -P)"
cd "$root"
/usr/bin/python3 -B verify.py
source deploy/env.bash
command -v colcon >/dev/null || { echo '缺少 colcon' >&2; exit 1; }
cd 03ros2_ws
names=(r1_base r1_interfaces r1_mission r1_ui r1_vision)
actual="$(colcon list --base-paths src --names-only | LC_ALL=C sort)"
test "$actual" = "$(printf '%s\n' "${names[@]}")" || { echo "包集合异常 $actual" >&2; exit 1; }
env -u PYTHONDONTWRITEBYTECODE colcon build --base-paths src --merge-install --packages-select "${names[@]}" \
    --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
cd "$root"
/usr/bin/python3 -B deploy/installed.py
