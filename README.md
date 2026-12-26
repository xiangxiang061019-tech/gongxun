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

## 当前版本（`main` · 实车可用保底基线）

- **下位机 `02Lower`**：`F429-R5.11`（OPS-9 原生段路线控制、X42S 512 kbps 共享总线、R 轴 S 曲线 + ZVD 抑振、Z 轴无开关反馈寻顶回零、机械臂安全联锁）。
- **上位机 `03ros2_ws/src`**：`Layer 91 / 62`（`20261224-turntable-fresh-stop-grab`）配合冻结基线包 `r1_base`、`r1_bringup`、`r1_interfaces`、`r1_navigation`、`r1_qr`、`r1_vision`：
  - 原料区转盘支持 3D 手眼直抓与新鲜转停门控（严格按任务码顺序抓取）；
  - 加工区 / 暂存区支持相机-OPS 外参看图直抓、直行补行程与固定站 `Update_OPS` 偏航刷新；
  - 对应离线迭代候选版本（`F429-R5.12 + Layer 92` 提速与三环精校）位于独立分支 `feat/r512-l92-speed-accuracy`。

> 说明：2026-12-24 现场基于本基线（`F429-R5.11 + Layer 91`）叠加临时热补丁已完成 8/8 全场流程实测；上述热补丁已正式收编于 `feat/r512-l92-speed-accuracy` 分支的 `Layer 92`。

在已安装依赖并完成构建的 ROS 2 Humble 环境中运行现有回归测试。

```sh
cd 03ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest src/r1_mission/test src/r1_base/test
```

公开仓库包含 OPS、下位机、ROS 2 上位机、历史上位机的完整源码、工程配置和第三方许可。运行日志、个人标定、凭据和编译产物由 `.gitignore` 排除。旧版 SSH 工具需要在界面输入密码或配置密钥。
