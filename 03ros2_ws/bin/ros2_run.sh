#!/bin/bash
# R1 ROS 2 节点统一启动器
#
# ★ 为什么需要这一层：ROS 2 节点必须 source /opt/ros/humble/setup.bash 和
#   工作空间 install/setup.bash 才有 ament 索引与环境变量。systemd 的
#   ExecStart 不经过 shell，直接写 `ros2 run ...` 会报
#   "Package 'xxx' not found"（找不到 ament 索引）。
#   用 bash -lc 也不行 —— login shell 会读 .bashrc，可能污染环境。
#   所以统一在这里 source，单元只调本脚本。
#
# 用法: ros2_run.sh <包名> <可执行名> [参数...]
#
# ★ 不要加 `set -u`：ROS 的 setup.bash 会引用 AMENT_TRACE_SETUP_FILES 等
#   可能未定义的变量，`set -u` 会让它在 line 8 直接
#   `unbound variable` 退出，表现为服务启动即 status=1/FAILURE。
set -o pipefail

WS=/home/youyeetoo/ros2_ws
ROS_SETUP=/opt/ros/humble/setup.bash

# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WS/install/setup.bash"

exec ros2 run "$@"
