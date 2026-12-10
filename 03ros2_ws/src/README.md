# R1 智能搬运 ROS2 工作空间源码

本目录是 R1 上位机的完整 ROS2 源码集合。R1 上的实际工作空间为：

```text
/home/youyeetoo/ros2_ws
```

## 包结构

| 包 | 作用 |
|---|---|
| `r1_interfaces` | 任务、状态、启停区、运动使能、机械臂、OPS、电机调试接口 |
| `r1_base` | 独占 `/dev/ttyS7`，在 02Lower 协议与 ROS2 之间转换 |
| `r1_navigation` | 标称地图、Costmap、SMAC、ConstrainedSmoother、MPPI Omni |
| `r1_mission` | 启停区选择、整条路线预规划、8 个赛点执行、二维码等待 |
| `r1_ui` | HTTP 网页、任务控制、视觉调参代理、机械臂/底盘调试 |
| `r1_camera` | 双相机唯一设备所有者 |
| `r1_qr` | 二维码识别并发布 `TaskCode` |
| `r1_vision` | 物料、圆环、转盘、夹取区视觉及 v3 调参 API |
| `r1_stream` | 两路 MJPEG 推流与叠加图 |
| `r1_board` | 旧版任务码看板，保留用于兼容；当前 HDMI 主屏由 `upper/src/screen` 提供 |
| `r1_watchdog` | 相机健康监视 |

## 数据链

```text
OPS -> 02Lower -> /dev/ttyS7 -> r1_base
     -> /odom, odom->base_link, /r1/base/pose_valid

N10P -> /scan only during the startup scan window
     -> processed compact obstacles
     -> /r1/startup_obstacles
     -> frozen global and local costmaps

After post-scan route planning, /scan is no longer consumed by either costmap.
The active Nav2 behavior tree is `plan_once.xml`: each new goal computes a
path once and follows it without periodic replanning or automatic costmap
clearing.

Nav2:
  map_server
  -> SmacPlanner2D
  -> ConstrainedSmoother
  -> MPPI Omni
  -> /cmd_vel
  -> r1_base
  -> 02Lower

r1_mission
  -> /r1/select_start_zone
  -> /r1/planned_route
  -> /r1/run_mission

r1_ui
  -> 浏览器 80 端口
  -> mission / OPS / lidar / vision / QR
```

## 冷启动约束

`r1_base` 在下位机尚未回传 OPS 时发布零位姿，只用于保持
`odom -> base_link` TF 存在，使 Nav2 能完成 lifecycle 初始化。

此时：

```text
/r1/base/pose_valid = false
```

任务节点会拒绝规划路线，并返回：

```text
OPS pose is not valid yet
```

不得用零位姿跳过检查发车。

## 启动

离线 OPS 重放：

```bash
source /opt/ros/humble/setup.bash
source /home/youyeetoo/ros2_ws/install/setup.bash
ros2 launch r1_bringup r1_full.launch.py \
  use_replay:=true \
  start_lidar:=false \
  start_navigation:=true \
  start_mission:=true \
  publish_static_map_odom:=false \
  publish_map_to_odom:=true \
  ops_local_origin:=false \
  replay_speed:=0.01
```

离线仿真时若小车不在比赛场地上，应先停止 `r1-lidar.service`；
否则真实桌面点云会进入标称比赛地图，造成规划失败。

真实比赛模式由：

```text
r1-competition.service
```

启动。该服务默认保持底盘运动关闭；收到“开始比赛”后，任务节点才通过
`/r1/base/set_motion_enabled` 打开运动，完成、取消或故障后自动关闭。

## 测试

当前自动化测试：

```text
20 tests passed
0 errors
0 failures
```

执行：

```bash
cd /home/youyeetoo/ros2_ws
colcon test --packages-select \
  r1_interfaces r1_base r1_mission r1_navigation r1_bringup r1_ui
colcon test-result --verbose
```

## 串口所有权

`/dev/ttyS7` 只能由 `r1_base` 打开。网页和 HDMI 不得直接打开串口。
网页中的速度、机械臂、夹爪、OPS 和电机调试全部经 ROS2 服务转发。
