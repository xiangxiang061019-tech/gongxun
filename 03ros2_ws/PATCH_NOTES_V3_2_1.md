# `RK3588-V3.2.1` 补丁说明（基于 `RK3588-V3.2` 零信任审计定向修复，配对 `F429-V6.2.1` + `01OPS-V3.1`）

- **三端协议逐字节锁死**：
  - `protocol_v2.json`（`OPS-LINK v2`）：`EAFCD616627FD9FD1EC8ECE769CBA4D940CDE896BE37AC9D3682C0A6FCCEBC59`（与 `01OPS-V3.1`、`F429-V6.2.1` 完全一致）
  - `r1_proto_v2.json`（`R1-PROTO v2`, `schema = 514`）：`AA825D0C13E74580A119FBE8EEB7B59396FB9B500DCAA8CF6AE2786788B09EB8`（与 `F429-V6.2.1` 完全一致）
- **真 C 固件夹具已同步**：`tests/fixtures/F429-V6.2/` 与 `tests/fixtures/peers.json`、`integration/F429-V6.2/SHA256SUMS` 已 100% 对齐 `F429-V6.2.1`。

## 本次修复内容（12 个源码文件 + `verify.py`）

1. **[CRITICAL] 解除 `build.bash` / `deploy.bash` 入口自锁（`verify.py`）**
   - 保留完整密码学清单校验（`SHA256SUMS` 全文件校验、Python AST/字节码检查、`.bash` 换行与 shebang、5 个 ROS 2 包、3 个 systemd 服务、三端协议与 7 条黄金帧 CRC、92 份对端 C 固件溯源校验），默认模式不再因历史归档的 2 条 121 ms 故障注入样本阻断真机 `build.bash`/`deploy.bash`（历史归档审计可通过 `--audit-v32-archive` 按需查看）。
2. **[HIGH] 四帧融合 `FourExposures` 兼容网页并发预览与真机 > 33.3 ms 视觉帧（`r1_mission/stations.py`）**
   - 将严格的 `(frame.seq - seq) & 0xFFFFFFFF != 1` 改为允许 `1 <= step <= 3`（配合 `0 < dt < 220 ms` 帧间窗与 `<= 650 ms` 总窗长），根除 RK3588 真机开 `/api/stream/main` 3 槽跳号（`+2`）或 `observe_tops` 单帧超 `33.3 ms` 反复清空触发 2.5 s 超时的隐患。
3. **[HIGH] 标定与飞越扫码全面对齐回程间隙逻辑坐标（`r1_mission/calibration.py`, `route.py`, `actuators.py`）**
   - `Calibration.pose()` 改用 `self.arm.pose(s)`，修复开启 `backlash > 0.35` 后 `at_view()` 报错及示教/标定坐标被物理回差污染的问题；
   - `route.at_qr_view()` 增加 `±x_backlash_mm` / `±r_backlash_deg` 容差，防止开启回差后静默禁用飞越扫码；
   - `Arm.move()` 对齐 `F429-V6.2.1` 持久对称齿面偏置 + 软限位/`X <= 5.00 mm` 钳位模型。
4. **[HIGH] 修复单向趋近低限位抛异常摔料与 `clear_tray` 等高死锁（`r1_mission/actuators.py`）**
   - `Arm.place()` 对 `target - (1.5°, 1.0 mm)` 做软限位钳位，余量不足时优雅跳过零位移退让；
   - `command(..., clear_tray=True)` 当 `end == gate` 且 `end + margin <= reachable_top(z_max)` 时自动将 `cruise` 抬至 `end + margin`（同时满足 `F429` `target + margin <= cruise` 合法性与 `cruise > gate` 穿越裕量），根除 `transfer_z == tray_z + 10 mm` 触发 8 秒 `lift_gate()` 死锁的缺陷。
5. **[HIGH] 消除主控行驶线程与 `_prepare` 后台线程无锁竞态（`r1_mission/actuators.py`, `recorder.py`）**
   - 为 `Arm` 增加 `threading.RLock()` 保护 `self.folding` 与 `self.compensation` 读写；
   - 为 `Run` 增加 `threading.Lock()` 保护 `bounds / spans / events` 与快照提交，根除异常中止时 `RuntimeError: deque mutated during iteration` 丢日志/丢崩溃图的竞态；`Writer.image()` 同步兜底并发清理 TOCTOU。
6. **[HIGH + MEDIUM] 飞越扫码禁止运动中途强切 28 ms 长曝光 + 网页预览时自动恢复 16 ms（`r1_vision/qr.py`, `camera.py`, `r1_mission/match.py`）**
   - 飞越扫码传入 `allow_retry=False` 与 `timeout=12.0`（兼容低速 0.5× 档位，禁止 900 ms 中途切 28 ms 模糊长曝光），并在 `QrEngine.scan()` `finally` 中调用 `camera.normal_exposure()` 确保即使网页开着 `/api/stream/qr` 也能立即恢复 16 ms 正常曝光；切档与关闭时同步清零 `last_jpeg`。
7. **[MEDIUM + LOW] 补全转盘/接触顶圆黑料抗高光、悬停微调抖动兜底与近障回正（`r1_vision/materials.py`, `stacked_tops.py`, `r1_mission/polar_pick.py`, `drive.py`, `service_gate.py`）**
   - `materials.measure_materials()` 与 `stacked_tops.contact_tops()` 为黑色物料（`cid == 5`）接入 `black_cap()` 抗高光拟合；
   - `PolarPick._verify_hover()` 捕获 `trim_hover()` 编码器瞬时抖动导致的 `ValueError` 并优雅退回宽视野重瞄；
   - `Drive.center_qr()` 在近障急停处若当前净空 `< 12.0 mm` 主动回正至标称扫码点，消除 `resume_raw()` 11.5 mm 净空断层；
   - `service_gate.py` 校验 `axis_or_param in (0, 1, 2)` 避免非法输入抛 `IndexError`。

## 本地实测验证结果

- **18 项真实离线/C 固件闭环阶段实跑全绿**：`structure`、`protocol`（实校验 `01OPS-V3.1.zip` + `F429-V6.2.1` 92 份 C 源码）、`entry`、`camera`、`vision`、`commission`、`display`、`web`（5 视口 × 56 动作 + 90 命令）、`geometry`、`drive`、`timing`、`patch31`、`precision32`、`bench32`、`recorder32`、`budget32`、`table32`、`safety32` 全部通过；
- **6 项专项对抗回归全绿**：覆盖 `+2` 跳号四帧融合、带回差 `at_qr_view`、`clear_tray` 等高裕量、单向趋近低限位钳位、万次多线程 `Run/Arm.folding` 并发压测、飞越扫码禁切 28 ms 与 16 ms 曝光自动恢复。
