# 01OPS-V3.1 补丁说明

STM32F103C8T6 · Keil 目标 `ops9` · 2026-12-28 · 离线验证

**关键结果**　方向 2、航向 +90°、前进 1 m 时，默认整脉冲给出世界位移 **(0, +1000.05) mm**。可精确表示 1 m 的输入给出 **(0, +1000.00) mm**。大直流零偏下可启动标定，常规 ZUPT 保持原阈值。

**精度边界**　(50, −30) mm 杆臂在 Q8 和精确整步标定测试中通过 0.05 mm 闭合门槛。额外的默认尺度整脉冲实验未达到该门槛，详见下文。未连接实车、传感器或下载器。

## 改动与行号

以下为发布包内一基行号。71 个构建输入仅改动 7 个，其余 64 个与 V3 原包逐字节相同。

| 项目 | 文件与行号 | 修改 |
|---|---|---|
| C1 | [App/ops9_control.c](App/ops9_control.c#L46) 46–62、64–83、191–200 | 先完成安装方向变换，再在车体坐标中取反 ax、bx。世界位移按 R(+ψ) 旋转，杆臂增量取 (R₀−R₁)l。保留 Q30/Q32 运算。 |
| M1 | [App/imu.h](App/imu.h#L15) 15，[App/imu.c](App/imu.c#L41) 41–47、70、116–146、411、489、503–505，[App/ops9_session.c](App/ops9_session.c#L52) 52–59 | 共用原峰峰值窗口，另计 500 ms 静止时间。轮动、超幅、接收故障或速率过期清除候选。命令 4 和命令 3 持久化改用 still_pp，保留双轮、现场计数、陀螺和位姿检查。 |
| M2 | [Core/Src/tim.c](Core/Src/tim.c#L56) 56–63、102–108 | 两路均先清 CC1E，再设 CC1S=01，保留 TI1FP1 上升沿、IC1F=6 和向上计数。 |
| M3 断流 | [App/imu.c](App/imu.c#L289) 289–308 | 间隔超过 350 ms 时退出 ZUPT，P00、P11 至少回到初值，P01 清零，P52 恢复为 R_GZ，保留偏置。 |
| M3 标定 | [App/imu.c](App/imu.c#L397) 397–398、408–464 | 每次命令共享 5 次重试额度。第 6 次失败后退出 busy、复位 RX 与滤波状态。成功解锁不会补充次数。 |
| L1 | [Core/Src/main.c](Core/Src/main.c#L51) 51–54 | TIM1、TIM2 完成初始化后再进入 GPIO 初始化，使能 EXTI15_10。 |
| L2 | [App/calibration.c](App/calibration.c#L106) 106–108 | 解锁成功后、擦除前清 EOP、PGERR、WRPERR。 |
| L3 | [App/calibration.c](App/calibration.c#L51) 51–60、110–112、119–120、131–132 | 通过 volatile const uint8_t 指针逐字节读取 A/B 记录与擦写结果，原有 CRC、最后提交和掉电恢复顺序保留。 |

## 编译与镜像

Arm Compiler 6.24 在两个新目录全量编译。两份日志的第 33、35 行相同，见[构建 A](validation/keil_build_A.log#L33)和[构建 B](validation/keil_second_build_B.log#L33)。

```text
Program Size: Code=27848 RO-data=1444 RW-data=12 ZI-data=9852
"ops9\ops9.axf" - 0 Error(s), 0 Warning(s).
```

- ROM **29,304 B**，RAM **9,864 B**。加载数据含对齐共 **29,312 B**，最后一字节 `0x0800727F`，上界 `0x08007280`，距 `0x0800F800` 还有 **34,176 B**。A/B 页仍从 `0x0800F800` 和 `0x0800FC00` 开始。
- [AXF](firmware/01OPS-V3.1.axf)、[HEX](firmware/01OPS-V3.1.hex)、[BIN](firmware/01OPS-V3.1.bin) 两轮分别逐字节相同。[MAP](validation/ops9.map)与[分散加载配置](validation/ops9.sct)均限制 IROM 为 `0xF800`。独立超限试验触发 L6406E/L6407E。
- [AXF 回放](validation/m3.json)验证 72 MHz、BRR `0x271/0x4E`、DMA1 Ch4–7、BASEPRI `0x20`、两路 CCMR1 低字节 `0x61`、中断使能顺序及计数回绕 (+7,+1)。两次写 Flash 均见清标志 `0x34`，冷启与两次擦写共读 432 个单字节。仅验证寄存器访问及模拟外设行为。

## 回归实测

GCC 16.1 优化版、UBSan trap、MSVC 14.51 ASan 各通过 **25,608,603** 条断言。[新增测试](tests/test_patch.h)及[完整 GCC 日志](validation/gcc.log#L40)保留输入和输出。V3 的旧圆弧断言会在原 `test_navigation.h` 第 61 行要求镜像 Y。已按右手系重算圆弧参考、原地转动的轮脉冲与杆臂关系和 AXF 对照值。原场景、容差和三条黄金帧保留。

```text
PASS SO2 axes 40 paths, 4 mounts x 5 headings x 2 axes, det +1, peak 0.050000 mm, +90 forward default (0, 1000.05) mm, calibrated (0, 1000.00) mm
PASS lever (50,-30) mm +/-360 deg, Q8 unit scale and STEP scale 0.97531970, peak 0.0000/0.0000 mm, closure 0.0000/0.0000 mm
PASS signed SO2 arcs 288 sweeps, 28800 points, 4 mounts, closed-form peak 0.007045 mm
PASS DC +0.60 +/-0.05 dps (codes 9,11), 499 ms MOVING, 500 ms still_pp=1 zupt=0, SAVE and cmd4 OK, 5 TX, busy cleared in 20086 ms
PASS PP gate wheel/late STEP, 3 vs 4 gyro codes, same-batch spike, RX fault, stale gyro and tick rollover
PASS TX abort 5 phases, 5 retries total, persistent error 107 ms, lost IRQ 131 ms, worst 20296 ms incl. HW wait, RX and next command recovered
PASS 2000 ms gap p11 2408402 -> 305000000, p52 10668 -> 4000000, p00 10000000, p01=0, finite, pose invalid until ZERO
PASS gap boundary 350/351, 2000, 65000 and near-u32 wrap, covariance SPD and 500+200 ms re-lock
PASS Flash W1C 0x34 only after unlock, before erase, failed write rollback and clean retry
PASS OPS-LINK v2 complete: 25608603 assertions
```

- [历史 V9 对照](validation/v9.log)在默认几何下覆盖四种安装方向，89,600 点最大差 0.00008217 mm。主机和 AXF 上的正反向弧线均用独立参考计算。超出桥接窗口后仍需显式重定位。
- 500 ms 后单独开放标定。峰峰值无法区分恒定角速度与直流偏置，须在确认静止时发起。ACK 只表示受理，持续 TX 故障后无法确认 HWT101 内部标定状态。
- **整脉冲分辨率**　Q8 采用单位尺度，整步测试按逆解设置公共尺度 0.97531970，每步恰为 1、4 脉冲。上述两组 ±360° 闭合量化值均为 0.00 mm。另用固件默认尺度 1、1，512 步正转时连续理想计数为 499.3637 和 1997.4547。就近取整得到 499 和 1997，闭合为 0.100 mm。256 组初相位最坏 0.151327 mm，固件相对同一整数输入的双精度轨迹最大差 0.007066 mm。见[独立分辨率实验](validation/encoder_resolution.log)。未改默认轮径或钳位输出。
- [跨项目互验](validation/peer.json)覆盖 196,608 帧和 6 条请求。V3 旧记录中的 RK 文件指纹与当前 RK3588-V3 发布包不同，V3.1 已重跑并绑定当前两端源码。协议与黄金帧不变。

## 身份与复验

基线 `01OPS-V3.zip` 的 SHA-256 为 `0331340c59b2efac5c4baed146891be4462a9d12507aabdd12eb42f70f47d0e8`。三端 [protocol_v2.json](protocol_v2.json) 的 SHA-256 均为 `EAFCD616627FD9FD1EC8ECE769CBA4D940CDE896BE37AC9D3682C0A6FCCEBC59`。460800 bps、100 Hz，POSE / ACK / CMD 载荷为 28 / 32 / 28 B。

[原清单](baseline/SHA256SUMS)保留 V3 字节，[根清单](SHA256SUMS)覆盖 V3.1 新文件。[原校验脚本](tests/verify_release.py)和[原互验脚本](tests/check_peers.py)字节未变。解压后在工程根目录执行首条命令即可本地复验。后两条需相邻基线、发布包、对端和[回放依赖](tests/requirements-m3.txt)或本机 Keil，详见[完整报告](REPORT.md)。

```powershell
python -B verify_patch.py
python -B verify_patch.py --parent ../01OPS-V3.zip --zip ../01OPS-V3.1.zip --m3 --f429 ../F429-V6 --rk ../RK3588-V3
python -B tests/rebuild.py --out ../ops-v31-clean --compare
```
