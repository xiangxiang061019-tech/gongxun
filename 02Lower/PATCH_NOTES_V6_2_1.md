# `F429-V6.2.1` 补丁说明（基于 `F429-V6.2` 零信任审计定向修复）

- **协议兼容性**：`protocol_v2.json`（`OPS-LINK v2`，`EAFCD616627FD9FD1EC8ECE769CBA4D940CDE896BE37AC9D3682C0A6FCCEBC59`）与 `r1_proto_v2.json`（`R1-PROTO v2`，`schema = 514`，`AA825D0C13E74580A119FBE8EEB7B59396FB9B500DCAA8CF6AE2786788B09EB8`）**零改动、逐字节保持一致**。
- **电机总线**：X42S 默认波特率保持 `512000 bps`（保留 `921600U` 编译开关与测试）；Z 轴（地址 5）全路径严禁 `0xF3(0)` 失能。

## 本次修复内容（8 个源码文件 + 1 个测试文件）

1. **[HIGH] 回程间隙软限位钳位与持久齿面偏置模型（`02Lower/APP/arm/arm_profile.c`, `arm_internal.h`, `arm_control.c`）**
   - 修复原版在 `g_x_backlash_mm > 0` 时缩回 `X = 0.00 mm`（及上下软限位）直接报 `BAD_PARAM` 拒收的缺陷：在软限位 `[lo, hi]` 及行车包络 `X <= 5.00 mm`（`<= 450` 脉冲）处安全钳位物理目标。
   - 将原版“仅反向单次脉冲”修正为**持久对称齿面偏置模型**（`logical_flank()` 基于逻辑坐标差分判定换向，`profile_complete()` 持久化真实方向）：消除同向续行丢偏置、同向小微调反向走错的物理错误；`SET_CONFIG(5/6)` 更新回差时同步清空轴方向记忆；`witness()` 方向翻转阈值由 `0.05` 提升至 `0.25` 避免 R 轴 2 脉冲（`0.067°`）超调误翻向。
2. **[MEDIUM] 托盘舵机中断安全与在途 `SET_POS` 保护（`02Lower/APP/servo/servo_bus.c`）**
   - `failed()` 增加 `__disable_irq()` 临界区并先置 `err = 1, valid = 0`，消除 `ServoTask` 抢占导致 `servo_tray_ready()` 读到撕裂状态的风险。
   - `servo_tray_release()` 在 USART6 `SET_POS` 已在途时不清除 `pending`，且 `SET_POS` ACK 后始终置 `target_valid = 1`。
   - `send()` 使用即时 `HAL_GetTick()` 计算 4 ms 超时截止时刻，防止低优先级抢占导致有效回包被误判超时。
3. **[MEDIUM] `FD_WAIT` 状态切换先于位置缓存清理（`02Lower/APP/arm/arm_profile.c`）**
   - 在调用 `motor_bus_arm_poll_start(..., 1U)` 清位置缓存并唤醒 `MotorBusTask` 之前先置 `p->phase = FD_WAIT`，消除行进预摆臂被 `ChassisTask` 抢占误触发 `TE_ACTUATOR` 的竞态窗口。
   - `arm_arch.c`：`start_lift()` 期间非急停 `ARM_STOP` 携带 `ARM_ARCH_WAIT_TRAY` 时优雅释放托盘并恢复 `ARM_STATE_READY`，不再锁故障态。
4. **[MEDIUM] 100 Hz 底盘控制参数对齐（`02Lower/APP/nav/ltv_lqr.c`, `APP/chassis/wheel_rls.c`, `APP/chassis/drive.c`）**
   - `ltv_lqr.c`：100 Hz（`dt < 0.015f`）Riccati 热启动初值升级为 `{650, 0, 0, 700, 0, 550}`，消除起步前 `50~80 ms` 35~38% 增益塌陷。
   - `wheel_rls.c`：100 Hz 遗忘因子升级为 `LAMBDA_SYNC = 0.996f`（恢复 2.5 s 遗忘视界）与 `LAMBDA_POLLED = 0.998f`（真正减半 4× 重叠轮速差分稳态噪声增益）。
   - `drive.c`：`ZONE_DEPART` 阻尼修正参考速度体坐标系旋转 `rotate(t->ref.vel, wrap(t->ref.pos.w - predict.w))`（实测 `peer` 预估最小净空由 `3.412 mm` 提升至 `3.856 mm`）；`dock_disagrees()` 排除 `PURE_TURN` 防止原地转误触发 `hold = 20`。

## 实测验证结果

- **Keil Arm Compiler 6.24 两次独立重建**：**`0 Error(s), 0 Warning(s)`**，两次产出 `.axf / .hex / .bin` 逐字节完全一致：
  - `S2-V6.2.1.axf` SHA-256：`df989199484e89a3ee8d7ed1f7dff5e6b3c48aebfece6caf66666c11f1d26d60`
  - `S2-V6.2.1.bin` SHA-256：`e1bece1d85f2a0c431c8e6a49f15c3678d47758e656c2a886ebea4560b7c5df2`
  - `S2-V6.2.1.hex` SHA-256：`e2c3f0cb817130f275c80c2783609c350dcfaf61ee45fc0cd387fe4a4f0e46b8`
- **内存与 DMA 核查（`firmware/S2-V6.2.1.map`）**：
  - `Total RO = 142,564 B (139.22 kB)`，`Total RW = 82,128 B (80.20 kB)`，`Total ROM = 142,596 B (139.25 kB)`
  - `RW_IRAM2`（CCMRAM）：**`0x00000000`（0 B）**
  - `.sram1_dma`（`0x20000018..0x200004fb`）：**`1,248 B`**（含 2 B 对齐）全部位于 SRAM1
- **GCC 16.1.0 + UBSan 全量 21 项主机测试**：**`21 / 21 PASS`（0 UBSan trap）**，涵盖 `golden / math / control / link / loop / stagger / panic / dma / hardware / seek / bus / bus9 / ride / ride9 / group / group9 / arch / arch9 / field / race / peer`。
