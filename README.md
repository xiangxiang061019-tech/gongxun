# R1 智能搬运机器人

| 目录 | 内容 |
| --- | --- |
| [`01OPS`](01OPS/) | STM32F103 OPS 定位固件、驱动、Keil 工程与测试 |
| [`02Lower`](02Lower/) | STM32F429 下位机固件、底盘和机械臂控制、Keil 工程与调试工具 |
| [`03ros2_ws`](03ros2_ws/) | R1 上位机 ROS 2 Humble 源码、地图、视觉、Web 界面及部署配置 |
| [`upper_legacy`](upper_legacy/) | 历史桌面上位机与屏幕 HMI 源码 |
| [`tools`](tools/) | OPS 分段导航回归与跑图预算工具 |

- [上位机工作区说明](03ros2_ws/README.md)
- [编码规范](docs/coding-rules.md)
- [跑图验收与时间预算](docs/route-validation.md)

固件工程入口为 `01OPS/MDK-ARM/ops9.uvprojx` 和 `02Lower/MDK-ARM/S2.uvprojx`。ROS 2 上位机来自 R1 的源码工作区，包含已验证的 OPS 航向与横移参数。分段导航候选默认关闭；通过 `ops_straight:=true` 显式选择。候选的实车顺滑度及纯跑图 60 秒目标仍待验证。

在仓库根目录可用 Python 3.10+（依赖 PyYAML）执行离线验证：

```sh
python tools/verify_ops_straight.py
python tools/route_budget.py
```

公开仓库保留源码、工程配置和第三方许可；运行日志、个人标定、凭据及可重新生成的编译产物不入库。旧版 SSH 工具需要在界面输入密码或配置密钥。
