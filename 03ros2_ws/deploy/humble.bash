#!/usr/bin/env bash
# Installed-Humble test only. No device permissions, user config, or live GUI.
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
source deploy/env.bash
source 03ros2_ws/install/local_setup.bash
unset DISPLAY WAYLAND_DISPLAY XAUTHORITY ROS_DISCOVERY_SERVER
export GDK_BACKEND=x11 GSETTINGS_BACKEND=memory NO_AT_BRIDGE=1
export ROS_DOMAIN_ID=78
/usr/bin/python3 -B deploy/installed.py
export PYTHONPATH="$PWD/tests:$PWD/deploy:$PYTHONPATH"
exec /usr/bin/python3 -B tests/installed_checks.py "$1"
