# R1 智能搬运机器人

| 目录 | 内容 |
| --- | --- |
| [`01OPS`](01OPS/) | STM32F103 OPS 定位固件（`01OPS-V3.1`）、驱动、Keil 工程与预编译 `.hex` |
| [`02Lower`](02Lower/) | STM32F429 下位机固件（`F429-V6.2.16`）、底盘和机械臂控制、Keil 工程与预编译 `.hex` |
| [`03ros2_ws`](03ros2_ws/) | R1 上位机 ROS 2 Humble 源码（`RK3588-V3.2.3`）、视觉、任务编排、Web 控制台与部署脚本 |
| [`docs/run_records_20270101`](docs/run_records_20270101/) | 实车完整两批通关数据（Run 37 & Run 39）、配置快照与耗时分析报告 |
| [`upper_legacy`](upper_legacy/) | 历史桌面上位机与屏幕 HMI 源码 |

- [上位机工作区说明](03ros2_ws/README.md)
- [2027-01-01 实车两批通关数据分析报告](docs/run_records_20270101/analysis_report.md)
- [编码规范](docs/coding-rules.md)
- [跑图验收与时间预算](docs/route-validation.md)

固件工程入口为 `01OPS/MDK-ARM/ops9.uvprojx` 和 `02Lower/MDK-ARM/S2.uvprojx`；已验证可烧录固件位于 `01OPS/firmware/01OPS-V3.1.hex` 与 `02Lower/firmware/F429-V6.2.16_S2.hex`。

## 当前版本（`main` · 完整两批实车通关基线）

- **定位节点 `01OPS`**：`01OPS-V3.1`（100 Hz 编码器 + IMU 融合与 ZUPT 零偏收敛）。
- **下位机 `02Lower`**：`F429-V6.2.16`（`fw_build_id = 0x00060210`，Keil `0 Error / 0 Warning`）：
  - X42S 共享 RS485 总线增强（`rotation_unsafe` Z 鲜度放宽至 250 ms + 启动前刷新、R 轴 `FD` 最低速保护与 `FD_WAIT` 自动重锁、`ARM_PRECISION_QUIET = 0.28°`、`z_follow_limit` 8.5/7.0 mm、通信喂狗宽容至 110 ms）；
  - 新增 HX-30HM 总线舵机硬件中位标定（`0x80` 写入 40 号寄存器设为 `2048`），彻底避免夹爪跨 0/4095 跳变。
- **上位机 `03ros2_ws`**：`RK3588-V3.2.3`（1080p30 视觉链路 + 极坐标转盘快抓 + 固定站视觉闭环 + 二层码垛）：
  - 原料区转盘快抓（严格按任务码顺序，单颗执行 `1.9–2.5 s`，含防强反光蓝料与防轮影合并黑料优化、转盘自动对中与 `after_xr` 位移防撞保护）；
  - 粗加工区 / 暂存区三环四帧定位、离墙偏差与夹爪遮挡自动微调、地面印刷区临时重叠脱困、二层顶圆定位与码垛；
  - Web 控制台新增舵机中位标定按钮、完整计时显示（无 180 s 强停）与临时扫码覆盖开关（`qr_override`）。

> 实车验证记录（2027-01-01）：本基线在实车赛场连续完成 **Run 37（`352.59 s`）** 与 **Run 39（`346.32 s`）** 两局完整 8 工位（`QR → 原料1 → 粗加工1 → 暂存1 → 原料2 → 粗加工2 → 暂存2二层码垛 → 返回启停区`）零故障通关，详细数据见 [analysis_report.md](docs/run_records_20270101/analysis_report.md)。

## 测试与部署

在已安装依赖并完成构建的 ROS 2 Humble 环境中运行回归测试：

```sh
cd 03ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest tests
```

公开仓库包含 OPS、下位机、ROS 2 上位机、实车分析记录与第三方许可。运行日志、凭据和 Keil/ROS 编译中间产物由 `.gitignore` 排除。
