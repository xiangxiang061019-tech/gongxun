# RK3588-V3.2.2 与 F429-V6.2.2 联合验收报告

**六项修复的复现用例均通过。联合回归完成 20/20 个选定阶段，严格判据通过 20/22，整车不予放行。** Windows 主机上有两项最大耗时超限，单独复测仍然超限。下位机同伴回放的最小模型净空也低于 4 mm 独立复核余量。

本版测试日期为 2026-12-31。环境为 Windows AMD64、Python 3.13.14、OpenCV 5.0.0、GCC 16.1.0 和 Arm Compiler 6.24。执行了真实编译、上位机应用代码、下位机与 OPS 的主机 C 夹具、合成二维码解码、浏览器交互和故障注入。串口、工位、机械臂、摄像头控制和底盘运动均采用离线模型或替身。未烧录、未连接设备、未部署服务。未在 RK3588 或实车上测量。

[本版主批次](acceptance/summary.json) · [执行日志](acceptance/run.log) · [隔离复测](acceptance/isolated/summary.json) · [六项回归](acceptance/patch322/result.json) · [最终 ZIP 核对](acceptance/archives.json) · [源码变更](acceptance/delta.json)

## 1　六个问题的处理与结果

| 项目 | 改动 | 本版实跑结果 |
| --- | --- | --- |
| 低 Z 位开轮 | 上位机对非零调轮做故障、静止、三轴、X/Z 和限位回读检查。F429 在空闲和行驶中均检查 Z 回零、实时编码器、目标高度和 X 包络，保留停车与急停 | Z 60 mm、门槛 100 mm。服务发包前拒绝，直发调轮与微动均返回 BUSY，150 ms 后仍静止且无故障。下位机另测 6 类异常各 3 种命令，共 18 次拒绝，等高放行，行驶中跌破门槛撤销行驶 |
| 装卸位独立换槽 | 槽号、舵机原始值和服务共用停稳、反馈、净高及圆周角差检查。独立换槽扇区为 18° 加 R 回差，两侧边界均受保护。固件从现有 WAIT_TRAY 读取装卸目标，独立串口命令再检查 | X 20 mm、R 198°、Z 109 mm 时三个上位机入口均拦截，直发返回 BUSY，200 ms 观察期槽位保持 682。升至 119 mm 可换到 2048。另测两侧边界及 ±360° 等效角 |
| 自定义软限位 | 按固件的已知限位、两个可能齿面、标称和补偿独立取整计算 FD 物理目标，任何有越限可能的请求在首包前拒绝。保持原有到位公差 | 回差 1 mm 且 X 下限 1 mm 时，目标 1 mm 不发送。回差 1° 且 R 上限 210° 时，目标 210° 不发送。内部目标 2 mm 和 209° 可达，编码器分别为 1 mm 和 210° |
| 停车扫码被重复反馈覆盖 | 同一任务已有成功投票、已有在跑线程或已取消时不再开启解码线程 | OpenCV 合成合法二维码，实际执行识别及双帧投票。1、2、6 次到站回调始终只用 2 帧，均返回 156+231+615+132 |
| 扫码位补偿钳位 | 预检、扫码位和机械臂使用同一端点算法，独立保留 X 实测值 0 至 5 mm 与 Z 高度门槛 | X 4.50 mm、回差 1 mm 的正向目标被限至 5.00 mm，逻辑位置 4.50 mm，R 94°，扫码位与发车预检都通过。4.85 mm 的正补偿由 0.15 收至 0.14 mm，避免第 451 个计数 |
| 曝光恢复失败 | 切换与恢复根据驱动回读判定，每次至多两次尝试，失败显式上报并退出扫描。即使有预览占用也执行恢复 | 模拟 16 ms 恢复和 28 ms 切换各失败 1 次或 2 次，共 4 组。单次失败重试成功。两次失败均报错。恢复连续失败时实值仍为 28 ms，后续再次调用真正写回 16 ms |

[任务逻辑](03ros2_ws/src/r1_mission/r1_mission/match.py) · [服务入口](03ros2_ws/src/r1_mission/r1_mission/service_gate.py) · [执行机构](03ros2_ws/src/r1_mission/r1_mission/actuators.py) · [端点计算](03ros2_ws/src/r1_mission/r1_mission/arm_limits.py) · [相机](03ros2_ws/src/r1_vision/r1_vision/camera.py) · [扫码](03ros2_ws/src/r1_vision/r1_vision/qr.py) · [专项测试](tests/patch322.py)

**端点交叉检验。** 按 0.01 步长扫描 X 0 至 77.40 mm 和 R −180 至 360°，分别注入 0、0.15、0.35、1、3 五档回差，对两种方向调用当前 F429 的 arm_physical_goal。X 77,410 次，R 540,010 次，合计 617,420 次差异为零。[脚本](acceptance/endpoint_check.py) · [结果](acceptance/endpoints.json)

**协议不变带来的边界。** F429 原协议不接收 X 自定义下限和 R 自定义上下限。上位机据此保守拒绝风险目标，第三方直发端也须实施自定义边界检查。F429 复位后尚未获知装卸位时，独立换槽先要求 Z 已安全，且 X 已收回或 Z 在顶部。上位机始终按保存的装卸位检查，未示教时要求收臂并升顶。更改装卸位置后须通过配套联动重新建立固件的装卸参考。

## 2　联合验收范围

| 测试 | 结果 |
| --- | --- |
| [协议与映射](acceptance/protocol/result.json) | 92 个同伴输入全部匹配，10 个线类型、12 个布局、7 条黄金帧、4,944 个单比特破坏拒绝。对最终下位机 ZIP 另查 90 个源码文件和两份协议，对 OPS ZIP 查两个源码文件与一份协议 |
| [发车](acceptance/launch/result.json)及[入口](acceptance/entry/result.json) | 正常组 500 个相位，中位 99 ms、最大 109 ms。门槛应答丢失组 500 个相位，中位 103 ms、最大 114 ms，均小于 120 ms。使用 C 串口模拟、ROS API 替身和本机 HTTP 回环 |
| [行驶](acceptance/drive/result.json) | 5 档各 864 圈，累计 4,320 圈、34,560 次到站，模拟碰撞和误停均为 0 |
| [安全互锁](acceptance/safety32/result.json) | 自动转盘下降 2,520 例，违规下降 0，最小时间余量 0 ms。12 个补偿任务、576 次接触。预装 28 例及行驶包络 24 例，未授权启动均为 0。终点四轮确认最早 300 ms |
| [停机恢复](acceptance/safety32/shift.csv) | 尝试 230 次，普通 216 次，确认 684 次，恢复 33 次，保持锁存 3 次，最早恢复 240 ms，误差最大约 0.093 mm。不同统计项有交集 |
| [视觉](acceptance/precision32/result.json)及[转台](acceptance/table32/result.json) | 融合试验 1,024 次，注入 3 px，最坏误差 0.06324 px。眩光用例 288 个，转台节拍噪声 384 例 |
| [Web](acceptance/web/result.json)及[记录器](acceptance/recorder32/result.json) | 5 个视口，每个 56 项操作、90 次提交。记录器 37 局保留 30 局，队列未阻塞 |
| [下位机重编](acceptance/lower/dual.json) | S2 两次独立重编均为 0 错误、0 警告。HEX、BIN 和 AXF 装载内容匹配，BIN 共 143,168 B，AXF 两份调试节内容有差异。CCMRAM 0 B，SRAM1 DMA 1,248 B |
| [下位机主机回归](acceptance/lower/gcc/summary.json) | GCC + UBSan 全量 21/21，场地 264,960 次、schema 514 回路 8,832 圈、同伴回路 58,880 圈均无失败。最终 ZIP [解压复跑](acceptance/lower/gcc/extracted-quick.json)快速 21/21 |

下位机 peer 路径的最小模型净空 3.157363 mm，最小估计净空 3.399422 mm。内置判据要求大于零。若另按 4 mm 独立余量检查，模型最小值尚差 0.842637 mm。各路径族与取样不同，不能由 drive 的无碰撞结论推断实车具有 4 mm 余量。

## 3　未通过的严格判据

下表均为 Windows 主机墙钟，单位为 µs。主批次与下位机测试有并行时段。其他测试结束后，仅用一个 worker 再执行一次 geometry 与 timing，未改门槛、未丢弃极值，也未用复测覆盖主批次。两次严格入口退出码均为 2。

| 项目 | 判据 | 批次 | 中位 | P99 | 最大 | 达到或超过门槛 |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| FieldSDF | 最大 < 100 | [主批次](acceptance/geometry/sdf-timing.csv) | 2.6 | 5.901 | 153.0 | 2 / 8,000 |
| FieldSDF | 最大 < 100 | [单独复测](acceptance/isolated/geometry/sdf-timing.csv) | 2.3 | 7.001 | 109.0 | 1 / 8,000 |
| 视觉窄窗 | 最大 < 150 | [主批次](acceptance/timing/kernel-timing.csv) | 58.1 | 165.107 | 299.3 | 43 / 3,000 |
| 视觉窄窗 | 最大 < 150 | [单独复测](acceptance/isolated/timing/kernel-timing.csv) | 39.9 | 181.1 | 390.5 | 85 / 3,000 |

本轮执行对接和修复相关的 20 阶段。未跑全部 34 阶段、完整 1,296 局像素重放、ARM64 实机或真实 ROS 2 网络。没有据此更新整场达标时间或真机稳定性结论。板端时延、实际机械净空、实际曝光控制、制动与掉线停机仍须单独验证。

## 4　版本锁定与复验

- 父版 RK3588-V3.2.1.zip 的 SHA-256 为 `8f5231c5970e32891420bf7e8fc611ac7f3d6fca26795a86274992c714b6691a`。本版分发的 5 个 ROS 包版本均为 3.2.2。
- F429-V6.2.2.zip 的 SHA-256 为 `38bd06771febbc5cefff041eb40bf529ea734fdd1a5e9f665404c8d8dab42df9`。BIN 的 SHA-256 为 `05d893d6f9eb281c78d61fc0bc2f86536a92f278db59d80730094283876516d1`。原固件系列标识保持不变，现场应据镜像摘要核对补丁版本。
- R1-PROTO v2 的 SHA-256 为 `aa825d0c13e74580a119fbe8eeb7b59396fb9b500dcaa8cf6ae2786788b09eb8`，schema 514，TRAJ_SEG 88 B，DIAG_SNAPSHOT 68 B。OPS-LINK v2 的 SHA-256 为 `eafcd616627fd9fd1ec8ece769cba4d940cde896be37ac9d3682c0a6fccebc59`。协议文件与父版逐字节一致，01OPS-V3.1.zip 未改动。[三端来源](integration/README.md)
- 本版应用摘要为 `4c9df322bbcf7fcb7df7bf8959769669ddebdc9f5c4a83d7ab62a045c397edaf`，deploy 与 tests 摘要为 `5248a65f2c399f5dda81cf56b979ec3043ae9dbbbbdddd59f6cdf04bc1bb06ae`。验证脚本重算这两个值和两轮判据。acceptance 保存本轮记录。validation 沿用旧目录供历史对照，未将早期验收值计入本轮。

在解包根目录执行，需保留断言。正式回归用 01OPS-V3.1 原包与本版 F429 解压树。下列命令改用已核对的最终 ZIP，输出目录须为新的外部目录。Windows 本次配有 GCC、Zig、libjpeg-turbo 测试 SDK、动态库、无界面 Chrome 和摘要中列出的 Python 依赖。按本地路径设置 R1_TEST_JPEG_SDK 与 R1_TEST_TURBOJPEG。

```powershell
python -B verify.py
python -B verify.py --audit-v322
python -B deploy/qualify.py --strict --only structure protocol launch entry camera vision commission display web geometry drive timing patch31 patch322 precision32 bench32 recorder32 budget32 table32 safety32 --workers 4 --peers ../01OPS-V3.1.zip ../F429-V6.2.2.zip --output ../rk322-joint --jpeg-sdk $env:R1_TEST_JPEG_SDK --turbojpeg $env:R1_TEST_TURBOJPEG
python -B deploy/qualify.py --strict --only geometry timing --workers 1 --output ../rk322-isolated --jpeg-sdk $env:R1_TEST_JPEG_SDK --turbojpeg $env:R1_TEST_TURBOJPEG
python -B acceptance/endpoint_check.py ../rk322-endpoints
```

默认 verify.py 校验完整性、同伴和证据。--audit-v322 另按本次严格判据返回状态，预期为 2。旧版复盘入口与历史文件不代表当前测试结论。
