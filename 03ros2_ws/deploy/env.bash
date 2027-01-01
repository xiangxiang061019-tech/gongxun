#!/usr/bin/env bash
# Sourced only by the clean build and service wrappers.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
unset ROS_VERSION ROS_PYTHON_VERSION ROS_DISTRO ROS_PACKAGE_PATH VIRTUAL_ENV
unset R1_FIELD_LIB R1_VISION_LIB RK_RIG_LIB RK_SERIAL_LIB RK_GATE_LIB
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export PYTHONUTF8=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
test -f /opt/ros/humble/setup.bash || { echo '未找到 ROS 2 Humble' >&2; exit 1; }
source /opt/ros/humble/setup.bash
test "$ROS_DISTRO" = humble
