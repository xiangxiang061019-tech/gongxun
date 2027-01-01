# F429-V6.2.2 下位机验收报告

**结论　两次 Keil 重编和下位机 21 项离线回归通过。六项联合修复的原始复现用例均通过。整车尚未放行。** 本报告记录 2026-12-31 在 Windows x64 上的构建、主机执行和模型测量。未连接开发板、烧录器、摄像头、底盘或伺服总线。上位机其余阶段和主机耗时门槛见配套 RK3588-V3.2.2 的 REPORT.md。

## 工程与来源

- 原件为 F429-V6.2.1.zip，SHA-256 为 `5f352e79f00e6433548cdd75c935b8357f757551dd7d35b6db805ccbda6d1e72`。[父版清单](baseline/V6.2.1/SHA256SUMS)与[源码差异](02Lower.patch)可双向核对。1,720 个工程文件中只改了三个产品文件和五个测试文件，[变更列表](reports/delta.json)记录两代源码摘要。
- [S2 工程](02Lower/MDK-ARM/S2.uvprojx)的编译目标、散装文件和电机总线默认 512000 bps 保持原样。交付 [AXF](firmware/S2-V6.2.2.axf)、[HEX](firmware/S2-V6.2.2.hex)、[BIN](firmware/S2-V6.2.2.bin)、[MAP](firmware/S2-V6.2.2.map) 和[调用图](firmware/S2-V6.2.2.htm)。
- [OPS-LINK v2](protocol_v2.json) 的 SHA-256 为 `eafcd616627fd9fd1ec8ece769cba4d940cde896be37ac9d3682c0a6fccebc59`，与 01OPS-V3.1 一致。[R1-PROTO v2](r1_proto_v2.json) 为 `aa825d0c13e74580a119fbe8eeb7b59396fb9b500dcaa8cf6ae2786788b09eb8`。上下位机协议同原件，schema 514、TRAJ_SEG 88 B、DIAG_SNAPSHOT 68 B、原应答码及固件系列标识不变。用镜像摘要区分补丁版本。
- [联测版本](reports/joint/pair.json)锁定 RK3588-V3.2.2 应用和测试源码。回归夹具逐个核对 F429 的 90 个和 OPS 的 2 个源码文件。七条黄金帧、4,944 个单比特错误拒绝与 IDL 映射通过，见[协议结果](reports/joint/protocol.json)。

## 两次独立重编

Arm Compiler 6.24 在两个全新工程目录执行 S2 Rebuild。两次均为 0 错误、0 警告。[第一次日志](reports/v622_first.log) · [第二次日志](reports/v622_second.log) · [内存和镜像核对](reports/dual.json)

| 项目 | 本次测得 |
| --- | --- |
| Flash 装载内容 | 143,168 B，0x08000000 到 0x08022F3F，HEX 与 BIN 各自两次逐字节相同，两份 AXF 的装载段完全相同 |
| BIN SHA-256 | `05d893d6f9eb281c78d61fc0bc2f86536a92f278db59d80730094283876516d1` |
| HEX SHA-256 | `24bb22332e4ed091e3975684bd458d903dbbb061391bc0e6d0754635bc40bb3a` |
| 链接器尺寸 | Code 141,916 B，RO 1,216 B，RW 1,276 B，ZI 80,860 B，静态 RAM 共 82,136 B |
| 内存放置 | CCMRAM 0 B，SRAM1 中 DMA 共 1,248 B，10 个对象无重叠 |
| 任务栈 | 8 个任务的配置值减静态最大调用深度，最小差值 1,012 B。板上高水位待测 |

两份 AXF 全文件摘要不同。[逐节对照](reports/axf_sections.json)显示内容差异仅在 `.debug_info` 和 `.debug_str`。交付的五份产物均来自第一次重编。校验时重解 Intel HEX 的记录和向量表，并对照 AXF 与 BIN。

## 下位机本版回归

[原始汇总](reports/gcc/summary.json)记录 GCC 16.1.0、Python 3.13.14、编译参数和各项结果。执行完整的 UBSan 陷阱模式，21/21 通过，未触发未定义行为陷阱。[运行日志](reports/gcc/run.log)

| 测试 | 结果 |
| --- | --- |
| [空闲行车互锁](reports/gcc/link.log) | 低位、未回零、无缓存、251 ms 旧样本、少一编码器计数、目标低位共 6 类，手动、调轮、微动 18 次全部拒绝。等高放行，热更新抬门槛被拒，行驶中跌破门槛撤销命令，停车保留 |
| [场地扫描](reports/gcc/field.json) | 264,960 次，失败、碰撞和非预期停车各 0，最小净空 4.562642 mm，最大误差 0.943973 mm 和 0.060461° |
| [schema 514 回路](reports/gcc/race.log) | 8,832 圈，70,656 腿，失败 0，最小净空 4.999363 mm，严格停靠最大 0.891932 mm 和 0.082741°，快停最大 2.823278 mm 和 0.218996° |
| [同伴闭环](reports/gcc/peer.log) | current 58,880 圈，471,040 腿，失败、误停、紧急放宽各 0。最小模型净空 3.157363 mm，估计净空最小 3.399422 mm，最大误差 0.933099 mm 和 0.071642° |
| [512000](reports/gcc/arch.log) 与 [921600](reports/gcc/arch9.log) 模型 | 峰值时隙 6,570 / 5,750 µs，短降故障各 16/16 触发保持，最坏 45 ms，Z 卸扭矩 0 次。后一档只用于主机对照 |
| [停机路径](reports/gcc/panic.log)与[总线](reports/gcc/bus.log) | 覆盖死任务、DMA/TC 卡住、Z 优先 FE、心跳与租约丢失，测试断言全部通过 |

保留 field、race、peer 和 previous 的逐行 CSV。previous 属于本轮配套对照。peer 测试的内置净空门槛为大于零。若按 4 mm 独立余量复核，3.157363 mm 比它低 0.842637 mm。上述路径族和取样范围不同，不能用一组的较大余量覆盖另一组的最小值。

## 联合复现与改动范围

[六项用例](reports/joint/patch322.json)运行上位机逻辑和本版 C 夹具。以下位置均来自模型。时间门槛使用仿真时钟。

1. [行车许可](02Lower/APP/arm/arm_control.c)在空闲和运行期间均检查 Z 回零、就绪或运动状态、实际与目标高度、有效位置反馈及 X 包络。保留已核验的 FD 清缓存短时衔接。Z 60 mm、门槛 100 mm 时，调轮与微动直发均返回 BUSY，观察 150 ms 底盘静止。
2. [串口入口](02Lower/APP/rk/rk_rx.c)检查独立换槽。控制器从现有 WAIT_TRAY 指令记住装卸 Z 和 R。实测模型 X 20 mm、R 198°、Z 109 mm 时拒绝独立转盘，升到 119 mm 后从 682 正常到 2048。固件重置会清除装卸记忆。首次收到联动装卸目标前，只允许满足安全高度并已收臂或到顶部的独立请求。上位机同时按保存的装卸位检查，未示教时须收回并升顶。自动联动保留原有槽位确认和下降互锁。
3. 自定义 X 下限和 R 上下限没有线协议配置项。上位机按两个齿面、固件实际限幅和编码器取整提前拒绝危险目标，固件只掌握原有边界。回差 1 时，X 下限 1 mm 与 R 上限 210° 两例都在发送前拒绝。另测 [617,420 次有符号端点](reports/joint/endpoints.json)，两端差异为零。绕开配套上位机的第三方发送端也须执行自定义限位检查。
4. 停车扫码在 1、2、6 次到站回调下均保留首个有效双帧结果。
5. 扫码位 X 4.50 mm 经正补偿钳至 5.00 mm，逻辑位置与发车预检均正确。
6. 模拟 16 ms 恢复及 28 ms 切换写入失败。一次失败可重试，连续两次失败显式报错并结束扫描，支持后续再次恢复。

发车正常组 500 相位最大 109 ms，门槛应答丢失组最大 114 ms。[发车记录](reports/joint/launch.json) · [五档行驶](reports/joint/drive.json)

## 复验

解包后在本目录运行，输出指向外部新目录。保留 Python 断言。源码补丁双向恢复、镜像和记录校验只用标准库。最后一条需要 Windows 与本机 Keil 6.24，执行双重编译，不下载。

```powershell
python -B verify.py --static
python -B verification/verify_image.py
python -B verify.py --sanitize --jobs 4 --out ../f622-host-repeat
python -B verification/rebuild.py --work ../f622-clean-repeat
```

本版依据上面的入口及 reports 中的记录。旧补丁说明和 baseline 中的早期参考仅作历史材料。实际总线负载、物理净空、掉电、夹持、真机停距和各任务最坏时延需另行台架验收。
