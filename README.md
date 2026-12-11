# R1 智能搬运机器人

| 目录 | 内容 |
| --- | --- |
| [`01OPS`](01OPS/) | STM32F103 OPS 定位固件、驱动、Keil 工程与测试 |
| [`02Lower`](02Lower/) | STM32F429 下位机固件、底盘和机械臂控制、Keil 工程与调试工具 |
| [`03ros2_ws`](03ros2_ws/) | R1 上位机 ROS 2 Humble 源码、地图、视觉、Web 界面及部署配置 |
| [`upper_legacy`](upper_legacy/) | 历史桌面上位机与屏幕 HMI 源码 |

- [上位机工作区说明](03ros2_ws/README.md)
- [编码规范](docs/coding-rules.md)
- [跑图验收与时间预算](docs/route-validation.md)

固件工程入口为 `01OPS/MDK-ARM/ops9.uvprojx` 和 `02Lower/MDK-ARM/S2.uvprojx`。

## 当前导航版本

2026-12-11 按用户要求恢复 MPPI 导航基线。`03ros2_ws/src` 与小车回退后的源码逐文件核对，`r1-competition.service` 使用 Nav2 MPPI 执行路线。OPS 航向偏移为 `90°`，横移命令系数为 `-1.45`，清零航向为 `90°`。服务启动时关闭运动，任务流程负责使能底盘。

用户此前提供了完整跑图记录。本次发布核对了回退文件和运行服务，回退后的全图复跑及纯跑图 60 秒目标仍待实车验证。验证范围详见 [跑图验收记录](docs/route-validation.md)。

在已安装依赖并完成构建的 ROS 2 Humble 环境中运行现有回归测试。

```sh
cd 03ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest src/r1_mission/test src/r1_base/test
```

公开仓库包含 OPS、下位机、ROS 2 上位机、历史上位机的完整源码、工程配置和第三方许可。运行日志、个人标定、凭据和编译产物由 `.gitignore` 排除。旧版 SSH 工具需要在界面输入密码或配置密钥。
