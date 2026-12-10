# r1_base

ROS2 bridge for the current `IndustrialTraining/02Lower` firmware.

## Interfaces

- `/dev/ttyS7`, 460800 baud, exclusive ownership
- subscribes `/cmd_vel` (`geometry_msgs/msg/Twist`)
- publishes `/odom` (`nav_msgs/msg/Odometry`)
- publishes `odom -> base_link`
- publishes `/r1/base/pose_valid` (`std_msgs/msg/Bool`)
- publishes `/diagnostics`
- exposes motion, arm, gripper/arm, OPS and motor debug services

The RK V1 protocol is unchanged:

```text
A5 5A 01 type seq_le16 len_le16 payload crc16_le16
```

Velocity commands use the current 16-byte payload:

```text
vx_mm_s i32 | vy_mm_s i32 | yaw_mdeg_s i32 | flags[enable,estop] | reserved
```

Chassis status `0x81` supplies the OPS pose at offsets 38/42 and yaw at 49.
Forwarded OPS text `0x03` is preferred while fresh.

## Debug services

```text
/r1/base/set_motion_enabled
/r1/base/emergency_stop
/r1/base/service_reset
/r1/base/arm_command
/r1/base/ops_command
/r1/base/motor_debug
```

## Coordinate conversion

OPS map/display coordinates use `+Y=forward` and `+X=right`. ROS
`base_link` uses `+X=forward` and `+Y=left`.

With the OPS axes retained as the ROS `odom` axes:

```text
odom.x = OPS_X
odom.y = OPS_Y
odom_yaw = OPS_A + 90 degrees
```

This is controlled by `ops_*` parameters in `config/r1_base.yaml`.

## Serial ownership

Only one process may own `/dev/ttyS7`. The production web backend and HDMI
screen use these ROS2 services; they no longer open the tty directly.

`refuse_other_serial_owners: true` makes the node scan `/proc/*/fd` before
opening the tty. It refuses to start while any other process already has the
port open, including clients that do not use the cooperative flock lock.
After opening, it also sets Linux `TIOCEXCL`, so later opens by
non-cooperating processes fail instead of silently sharing the UART.

## Build and test

```bash
cd /home/youyeetoo/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select r1_base
source install/setup.bash
colcon test --packages-select r1_base --event-handlers console_direct+
colcon test-result --verbose
```

## Recorded OPS to `/odom`

No serial port is opened by the replay node:

```bash
ros2 launch r1_base r1_odom_replay.launch.py \
  input_file:=/home/youyeetoo/route_sim_20261121/ops_pose_50hz.jsonl \
  speed_scale:=1.0
```

It publishes `/odom`, `odom -> base_link`, `/r1/base/pose_valid`, and
`/replay/path`. Keep the real `base_node` stopped while replaying to avoid
two `/odom` publishers.

At real lower-controller cold start, `base_node` publishes a zero pose only
to keep the TF tree complete for Nav2 lifecycle activation.
`/r1/base/pose_valid` remains false until fresh OPS data arrives, and mission
route calculation is rejected while it is false.
