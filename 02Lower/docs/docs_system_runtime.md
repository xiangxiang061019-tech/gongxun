# S2 调度、串口和实时性

应用头文件统一放在 `APP/include/<模块>`，源码保留在 `APP/<模块>`。引用用 `#include "nav/nav_track.h"` 这样的模块路径。Keil 的 `APP/Headers` 分组可以找到全部应用头文件。CubeMX 的板级头文件放在 `Core/Inc`。

上位机生成路线。S2 保存通过校验的路线，在 `ChassisTask` 中用 OPS 位姿闭环计算 X42S 四轮速度。轮速和停机请求交给独立的 `MotorBusTask`。轮式里程诊断随遥测计算。机械臂和夹爪各自有任务。

| 任务 | 优先级 | 周期或唤醒条件 |
| --- | --- | --- |
| SafetyTask | Realtime | 5 ms 唤醒，100 ms 检查各任务心跳 |
| ChassisTask | High | 20 ms 计算底盘控制量 |
| OpsTask | AboveNormal2 | 5 ms 解析和发布 OPS 位姿 |
| RkRxTask | AboveNormal1 | DMA 事件，20 ms 轮询兜底 |
| MotorBusTask | AboveNormal | 接收、发送完成、队列通知或超时 |
| ArmTask | Normal | 10 ms 机械臂状态机 |
| RkTxTask | BelowNormal | 应答队列、发送完成或 50 ms 遥测时间槽 |
| ServoTask | BelowNormal | DMA 事件，10 ms 兜底，发命令间隔至少 20 ms |

周期任务使用 FreeRTOS 的绝对唤醒时间。错过的周期会被跳过，保留原来的时间基准。四轮同步速度组最快每 60 ms 提交一次，一组包含四条预装载命令和一次同步广播。应答超时、驱动器重试和停机确认由电机总线任务处理。

| 接口 | 接收 | 发送 |
| --- | --- | --- |
| UART4 / PA0 PA1，R1 `/dev/ttyS7`，460800 | 512 B 循环 DMA + 1024 B 环形缓冲 | 独立应答/遥测队列 + DMA，应答回到发送端 |
| USART1 / PA9 PA10，电脑调试串口，460800 | 512 B 循环 DMA + 1024 B 环形缓冲 | 独立应答/遥测队列 + DMA，与 UART4 独立序号 |
| USART2，OPS9，115200 | 256 B 循环 DMA + 1024 B 环形缓冲 | 命令队列 + DMA |
| USART3，X42S，512000 | 128 B 循环 DMA + 256 B 环形缓冲 | 电机队列 + DMA，任务等待完成和应答 |
| USART6，夹爪，1 Mbps | 64 B 循环 DMA + 128 B 环形缓冲 | 运动请求缓冲 + DMA，保持一个在途事务 |

正常收发由 DMA 和任务通知推进。UART4 与 USART1 可同时连接，收帧状态机和序号按端口隔离；同一时刻只有第一个有效运动源拥有底盘，另一路运动请求被拒绝。任一来源的停止/急停仍可直接生效。普通遥测广播到两路。UART 出错时，由所属任务恢复 DMA。发送中止出错时保护在途发送缓冲。调度器启动失败时，UART4 的故障提示仍有一次限时阻塞发送。

路线协议继续使用 `0x40` 到 `0x47`，上报导航状态用 `0x8B`。每个 DATA 块最多 11 点。S2 随块累计 CRC 并检查点位，COMMIT 确认点数、CRC 和检查结果。上位机收到提交成功后才可请求启动。

`0x88` 诊断帧保留 56 字节。偏移 14 是底盘最大周期间隔，单位 ms。偏移 42 和 46 是 `u32` 小端值，分别为底盘单轮循环最长耗时（µs，含抢占）和错过的调度周期累计数。偏移 16 到 23 为各任务的最小剩余栈，单位为 32 位字。偏移 30 为双 UART 接收 DMA 状态；偏移 50/52 分别为 UART4/USART1 最近接收序号；偏移 54/55 为当前运动源和路线源，`0xFF` 表示无。

实际实时性以连续下发、OPS 刷新和轮组同步同时运行时的板上统计为准。需读回累计统计时可断开上位机串口，运行 `py -3 tools/ops_fwd_check.py --port COM12 --seconds 3`；默认只接收状态，不下发指令。离线回归运行 `tests/run_host_tests.ps1`，用 `-Upper` 指定配套 UpperNav 源码目录以同时运行 C/Python 路线联测。
