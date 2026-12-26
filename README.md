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

## 当前分支版本（`feat/r512-l92-speed-accuracy` · 提速与三环精校）

- **下位机 `02Lower`**：`F429-R5.12`（R 轴 2 脉冲 ZV 抑振 + 450°/s / 900°/s² 上限、Z/X 原生高速 `0xFD`、夹爪 40 Hz 恒定遥测、精确 Z 旋转联锁）。
- **上位机 `03ros2_ws/src`**：`Layer 92 / 63`（`20261224-speed-accuracy-l92`）配合冻结基线包 `r1_base`、`r1_bringup`、`r1_interfaces`、`r1_navigation`、`r1_qr`、`r1_vision`：
  - 正式收编 2026-12-24 现场 8 项稳定热补丁（含 `STORAGE_2` 外圈三环优先配准与回退、补行程 `X=2 mm`、空爪容错、下行工作 Z 软着陆与卡滞重试）；
  - 修正手眼质心高度反投影并新增一键三环自动闭环精校（含径向畸变 `k1_radial` 联合拟合、独立复放验收、R 轴单向趋近与单环微调）；
  - 新增抬升-XR/托盘联动、快夹爪、回程相位跟踪（严格按 `batch.colors` 顺序）、`stations-95` 速度档与多项可切换提速开关。
- **实车可用保底基线**：位于 `main` 分支及标签 `v20261224-working-r511-l91`（`F429-R5.11 + Layer 91`）。

在已安装依赖并完成构建的 ROS 2 Humble 环境中运行现有回归测试。

```sh
cd 03ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest src/r1_mission/test src/r1_base/test
```

公开仓库包含 OPS、下位机、ROS 2 上位机、历史上位机的完整源码、工程配置和第三方许可。运行日志、个人标定、凭据和编译产物由 `.gitignore` 排除。旧版 SSH 工具需要在界面输入密码或配置密钥。
