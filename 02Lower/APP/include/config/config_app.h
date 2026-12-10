#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ================ 全局标定/参数集中配置：改这里适配机械与通信 ================ */

/* Board communication settings. Both links use 8 data bits, no parity, 1 stop bit. */
/* 串口波特率：UART4 / 底板串口4 连 R1 比赛主屏；
 * USART1 保留给电脑调试上位机；USART3 连 X42S 电机总线。
 * 2026-11-11：电机总线由 115200 提到 512000（驱动器支持档位：9600/19200/25000/
 * 38400/57600/115200/256000/512000/921600；460800 不支持）。所有驱动器必须同档。 */
#define RK_UART_BAUDRATE              460800U  /* UART4 / 底板串口4，8N1 */
#define MOTOR_BUS_UART_BAUDRATE             512000U

/* USART3 DMA bus. */
#define MOTOR_BUS_TX_QUEUE_LENGTH        32U
#define MOTOR_BUS_TX_TIMEOUT_MS          50U
/* 最短帧间隔。仍未满足时由总线任务让出 CPU，下一帧再发送。 */
#define MOTOR_BUS_FRAME_GAP_US           300U
#define MOTOR_BUS_MOTION_MAX_AGE_MS      100U
/* Poll observed wheel speed even while the application requests other registers. */
#define MOTOR_BUS_FEEDBACK_ENABLE         1U
/* 异步查询节拍：总线任务每隔这么久发一条查询（读请求优先于底盘反馈轮询）。
 * 512000 下一条查询+回帧约 0.4ms，10ms 节拍对总线几乎无占用。 */
#define MOTOR_BUS_QUERY_PERIOD_MS        10U
#define MOTOR_BUS_RPM_POLL_MS            20U
/* 发完查询后等回帧的最长时间：这期间不下发其它命令，避免回帧与命令在总线\r
 * 上撞车（驱动器从收到查询到回帧有几毫秒处理延迟，固定小窗口不够）。 */
#define MOTOR_BUS_REPLY_TIMEOUT_MS        2U  /* 实测最大回帧延迟约 0.72ms，留 2.7 倍余量 */
/* 连续多少次查询无响应就判定该地址离线，转入低频探测 */
#define MOTOR_BUS_OFFLINE_MISS_LIMIT       3U
#define MOTOR_BUS_OFFLINE_BACKOFF_MS    1000U
/* USART3 循环 DMA 缓冲。半满、满和空闲中断会搬运新增数据。 */
#define MOTOR_BUS_RX_DMA_SIZE           128U

/* ZDT X42S X firmware on USART3: F6 speed, FD trajectory position, fixed 0x6B. */
#define MOTOR_BUS_X42S_MAX_RPM           3000U
#define MOTOR_BUS_X42S_CTRL_MODE            1U

/* RK3588S must continuously send a valid command while motion is enabled. */
/* 通信超时：LINK=200ms 没有有效指令就失联停机；FRAME=50ms 帧内字节间隔超时则弃帧 */
#define RK_LINK_TIMEOUT_MS               200U
#define RK_FRAME_TIMEOUT_MS              50U
/* 底盘控制任务周期（osDelayUntil 锁定时基） */
#define CHASSIS_TASK_PERIOD_MS            20U

/* Send one protocol status frame immediately after UART4 is initialized.
 * This makes a reset visible even if a later RTOS object fails to start. */
#define RK_BOOT_STATUS_ENABLE              1U

/* X42S drive addresses on the shared USART3 bus. */
/* 四轴地址（共用一条总线）：0=FL 前左，1=FR 前右，2=RR 后右，3=RL 后左 */
#define CHASSIS_MOTOR_COUNT              4U
#define CHASSIS_MOTOR_ADDR_0             1U
#define CHASSIS_MOTOR_ADDR_1             2U
#define CHASSIS_MOTOR_ADDR_2             4U  /* 后右 RR = ID 4 */
#define CHASSIS_MOTOR_ADDR_3             3U  /* 后左 RL = ID 3 */

#define CHASSIS_DEBUG_IDLE_MS        800U  /* 调试模式空闲超时，之后恢复正常控制 */

/* One-key start / service-reset button.
 * PD1 has an internal pull-up; wire a normally-open button from PD1 to GND.
 * Short press: start the already loaded + aligned route.
 * Long press (>=2 s): re-init motors and restart the OPS session. */
#if defined(TEST_POSITION_BUS_DELAY)
#define START_BUTTON_ENABLE            0U
#elif !defined(START_BUTTON_ENABLE)
#define START_BUTTON_ENABLE            1U
#endif
#define START_BUTTON_PORT              GPIOD
#define START_BUTTON_PIN               GPIO_PIN_1
#define START_BUTTON_DEBOUNCE_MS       30U
#define START_BUTTON_LONG_MS           2000U

/* Mechanical values are intentionally centralized for calibration. */
/* 机械参数：轮半径、半轴距(L/2)、半轮距(W/2)，单位 mm（用于麦轮逆解） */
#define CHASSIS_WHEEL_RADIUS_MM       40.0f  /* 实测：驱动轮直径 80mm */
#define CHASSIS_HALF_LENGTH_MM       144.0f  /* 实测自转速率标定（R=40 时 L+W≈288mm） */
#define CHASSIS_HALF_WIDTH_MM        144.0f  /* 实测自转速率标定（R=40 时 L+W≈288mm） */

/* X layout: forward mm/s, left mm/s, CCW deg/s, signed wheel 0.1 RPM. */
#define CHASSIS_GAIN_FORWARD  1.0f
#define CHASSIS_GAIN_LEFT    -1.0f  /* 实测右移命令方向相反：只反横移轴，电机方向符号保持原值 */
#define CHASSIS_GAIN_YAW      1.0f
#define CHASSIS_GAIN_FL       1.0f
#define CHASSIS_GAIN_FR       1.0f
#define CHASSIS_GAIN_RR       1.0f
#define CHASSIS_GAIN_RL       1.0f
#define CHASSIS_WHEEL_LIMIT_RPM        180U
/* X42S receives a compact wheel-speed command every 50 ms.  The drive keeps
 * its native velocity loop; F429 adds only a light outer speed PID. */
#define CHASSIS_WHEEL_RAMP_RPM_S       300U
#define CHASSIS_WHEEL_COMMAND_RAMP_RPM_S 600U
#define CHASSIS_WHEEL_COMMAND_STEP_X10 \
    ((CHASSIS_WHEEL_COMMAND_RAMP_RPM_S * CHASSIS_TASK_PERIOD_MS * 10U + 999U) / 1000U)
#define CHASSIS_WHEEL_UPDATE_MS        50U
#define CHASSIS_STATUS_POLL_MS        100U
#define CHASSIS_PID_KP                 0.20f
#define CHASSIS_PID_KI                 0.06f
#define CHASSIS_PID_KD                 0.002f
#define CHASSIS_PID_CORRECTION_LIMIT_RPM 12.0f
#define CHASSIS_PID_INTEGRAL_LIMIT_RPM 20.0f
#define CHASSIS_PID_FEEDBACK_FRESH_MS  150U
#define MOTOR_BUS_CONTROL_ACK_MS       8U
#define MOTOR_BUS_X42S_SYNC_GAP_MS     3U
#define MOTOR_BUS_X42S_SYNC_ACK_ADDR   1U /* Only drive 1 replies to the sync broadcast. */
#define MOTOR_BUS_X42S_SYNC_QUERY_GAP_MS 3U

/* Motor order is front-left, front-right, rear-right, rear-left.
 * Change signs after a one-wheel direction test on the assembled chassis. */
/* 方向符号：装车后逐轮测试，若该轮转向反了就把对应 SIGN 改成 -1 */
#define CHASSIS_DIR_SIGN_0               1  /* FL 前左：单轮实测 + 为前进 */
#define CHASSIS_DIR_SIGN_1              -1  /* FR 前右：单轮实测反向，取反 */
#define CHASSIS_DIR_SIGN_2               1  /* RR 后右：单轮实测 + 为前进 */
#define CHASSIS_DIR_SIGN_3               1  /* RL 后左：单轮实测 + 为前进 */

/* Normalize each drive's reported RPM into the chassis command convention.
 * Full-route telemetry measured ID4/RR at -0.996 of the applied target while
 * the other three wheels tracked at +0.99. */
#define CHASSIS_FEEDBACK_SIGN_0          1
#define CHASSIS_FEEDBACK_SIGN_1          1
#define CHASSIS_FEEDBACK_SIGN_2         -1
#define CHASSIS_FEEDBACK_SIGN_3          1

/* Roller layout is fixed; RK reserved variant bytes do not change this chassis. */

/* OPS9 on S2 serial port 2: PA2 TX, PA3 RX, 115200 8N1.
 * RX circular DMA -> software ring -> task-side ASCII/CRC parser. */
#define OPS_DMA_BUFFER_SIZE              256U
#define OPS_RX_RING_SIZE                1024U
#define OPS_LINE_SIZE                    192U
#define OPS_POSE_TIMEOUT_MS              200U
#define OPS_STATUS_TIMEOUT_MS            300U
#define OPS_STATUS_PERIOD_MS             100U
#define OPS_TX_TIMEOUT_MS                100U
#define OPS_BOOT_RETRY_MS                1000U
#define OPS_COORD_LIMIT_MM          1000000.0f
#ifndef OPS_COORD_USE_DISPLAY
#define OPS_COORD_USE_DISPLAY              0U /* 0=new field X/Y; 1=legacy (OPS Y,OPS X) swap */
#endif

/* Competition route limits, with MAP pose aligned from OPS at the start. */
#define NAV_MAX_SPEED_MM_S             450.0f
#define NAV_MAX_YAW_DEG_S              130.0f

/* 轮式里程计仅用作遥测诊断 */
#define ODOM_WHEEL_DIAMETER_MM        80.0f   /* 实测驱动轮直径 */
#define ODOM_POS_UNITS_PER_REV      3600.0f   /* X 固件 0x36 单位 0.1° */
#define ODOM_HALF_LW_MM              216.0f   /* 实测标定：轮式 dθ 与 OPS 90° 对齐（L+W 等效） */
#define ODOM_YAW_SIGN                  -1.0f  /* 车体 yaw 正方向与 OPS 航向相反 */

#define NAV_YAW_COMMAND_SIGN             +1.0f  /* 当前电机方向下，正 yaw 指令使车体逆时针；OPS A 与场地逆时针同向 */
#define NAV_LATERAL_COMMAND_SIGN         -1.0f  /* 当前底盘 vy 正方向为右，场地 left 需反号 */

/* 航向闭环：扫频辨识（30°/s、0.1→1 Hz）得到执行器近似
 * K/(1+tau*s) * exp(-delay*s)，其中 tau < 5 ms。 */
#define NAV_YAW_MODEL_GAIN               1.286f
#define NAV_YAW_MODEL_DELAY_MS           145U
#define NAV_YAW_CMD_ACCEL_DPS2           500.0f
#define NAV_YAW_PID_KP                     3.20f
#define NAV_YAW_PID_KI                     0.20f
#define NAV_YAW_PID_KD                     0.25f
#define NAV_YAW_PID_I_LIMIT_DEG            5.0f
#define NAV_YAW_PID_I_ZONE_DEG             4.0f
#define NAV_YAW_DEADBAND_DEG               0.12f
#define NAV_YAW_SETTLE_RATE_DPS            0.80f

/* Manual velocity mode receives a body yaw-rate target from R1.
 * Feedforward removes the measured actuator gain; PI corrects load and delay. */
#define NAV_YAW_RATE_KP                    0.18f
#define NAV_YAW_RATE_KI                    0.025f
#define NAV_YAW_RATE_KD                    0.02f
#define NAV_YAW_RATE_I_LIMIT_DEG           15.0f
#define NAV_YAW_RATE_I_ZONE_DPS             8.0f
#define NAV_YAW_RATE_DEADBAND_DPS           0.20f
#define NAV_YAW_RATE_FF              (1.0f / NAV_YAW_MODEL_GAIN)

/* ==================== 安全监控 ==================== */
#define SAFETY_IWDG_ENABLE                    1U   /* 独立看门狗（约 4s 超时） */
#define SAFETY_CHECK_MS 100U                 /* 心跳检查周期 */
#define SAFETY_BEAT_CONFIRM_CHECKS 3U        /* 连续确认次数后才锁存急停 */
#define SAFETY_MOTOR_FEEDBACK_TIMEOUT_MS 300U /* 底盘轮速反馈超时 → 停机 */
#define SAFETY_BEAT_TIMEOUT_MS              500U   /* 任务心跳超时 */

/* ==================== 幻尔 HX-30HM 总线舵机（夹爪） ====================
 * 接在串口6：PC7=RX / PC6=TX（USART6），1 Mbps，8N1
 * 注意：串口3 与闭环步进接口是同一路 USART3，不能接舵机 */
#define SERVO_ENABLE                      1U
#define SERVO_ID                          1U
#define SERVO_BAUDRATE                1000000U /* 官方例程值；先测 1M */
#define SERVO_POLL_PERIOD_MS              20U  /* 指令下发/解析周期 */
#define SERVO_POSITION_POLL_MS           100U
#define SERVO_RETRY_MS                   150U  /* 无应答后重试间隔，避免刷屏式重发 */  /* 空闲时读位置周期 */
/* Three-point gripper calibration. The center point must be mechanically
 * between closed and open; raw position differences must be visible enough
 * to avoid accepting a double-click as a valid calibration. */
#define SERVO_CAL_MIN_DELTA_RAW            16U /* 16/4096×360° ≈ 1.4° */
#define SERVO_CAL_POSITION_MAX_AGE_MS     500U
/* ==================== 机械臂（ZDT X 固件，0.1° 位置模式） ====================
 * 轴映射（用户确认）：
 *   axis0 = 升降轴（Z），电机地址 5
 *   axis1 = X 轴（伸缩），电机地址 6
 *   （转台轴预留 axis2，地址 7）
 * 位置单位：驱动器 0.1°，换算 mm 需要 mm_per_rev（每电机转一圈的直线位移），待标定。
 * 标定法：发 MOVE_ABS 10.00mm，卡尺量实际位移 L，新值 = 40.0 × L / 10.0。
 */
#define ARM_AXIS_COUNT                    2U

/* --- axis0：升降轴（Z）--- */
#define ARM_Z_MOTOR_ADDR                  5U
#define ARM_Z_DIR_SIGN                      1
#define ARM_Z_MM_PER_REV                 40.0f /* 20T GT2 同步轮：20×2mm=40mm/圈 */
#define ARM_Z_MIN_MM                      0.0f
#define ARM_Z_MAX_MM                    144.7f  /* 实测行程（20T GT2：40mm/rev × 3.617 圈） */
#define ARM_Z_SPEED_MM_S                120.0f
#define ARM_Z_ACCEL_MM_S2               800.0f

/* --- axis1：X 轴（伸缩）--- */
#define ARM_X_MOTOR_ADDR                  6U
#define ARM_X_DIR_SIGN                      1 /* 现场确认：正方向朝伸出端 */
#define ARM_X_MM_PER_REV                 40.0f /* 20T GT2 同步轮：20×2mm=40mm/圈 */
#define ARM_X_MIN_MM                      0.0f
#define ARM_X_MAX_MM                    77.4f  /* 实测行程（20T GT2：40mm/rev × 1.934 圈 ≈ 77.36mm） */
#define ARM_X_SPEED_MM_S                120.0f
#define ARM_X_ACCEL_MM_S2               800.0f

#define ARM_JOG_SPEED_MM_S                2.0f  /* 手动点动速度（慢） */
#define ARM_JOG_MAX_MM                    2.0f  /* 单次点动最大行程 */
#define ARM_MOVE_TIMEOUT_MS              8000U
#define ARM_POSITION_POLL_MS              200U
#define ARM_ARRIVE_POLL_MS                 50U
#define ARM_ARRIVE_TOL_MM                 0.20f /* 到位判定：位置与目标允许偏差 */
/* ---- 原点开关 ----
 * Z 轴（升降）：限位开关接 PA12，高电平触发（未触发=低电平，配置内部下拉）。
 *   arm_init() 配置 PA12 数字输入和内部下拉。
 * X 轴：尚未接开关，回零 = 当前位置设为零（软原点）。 */
#define ARM_Z_HOME_SWITCH_ENABLE           1U
#define ARM_Z_HOME_PORT                 GPIOA
#define ARM_Z_HOME_PIN            GPIO_PIN_12
#define ARM_Z_HOME_ACTIVE_HIGH             1U /* 实测：按下=高电平，内部下拉 */
#define ARM_Z_HOMING_SPEED_MM_S           8.0f  /* 快速搜索速度（须 >5.4mm/s，否则低于堵转转速阈值会被误判堵转） */
#define ARM_Z_HOMING_SLOW_MM_S            3.0f  /* 二次逼近速度（行程 <=2mm，2 秒内完成，不会触发堵转保护） */
#define ARM_Z_HOMING_DIR_SIGN              -1    /* 朝开关方向（负=往下） */
#define ARM_Z_HOME_BACKOFF_MM             2.0f  /* 快速碰到后先退开再慢速逼近 */
#define ARM_Z_ZERO_OFFSET_MM              0.5f  /* 最终清零前再向上退这么多，零点离开关 0.5mm（避开弹簧回顶） */
#define ARM_Z_HOMING_MAX_MM            200.0f  /* 搜索行程上限（超过 Z 轴总行程，实际由 60s 超时兜底） */

/* X 轴（伸缩，电机 6）：限位开关接 PA11，高电平触发 */
#define ARM_X_HOME_SWITCH_ENABLE           1U
#define ARM_X_HOME_PORT                 GPIOA
#define ARM_X_HOME_PIN            GPIO_PIN_11
#define ARM_X_HOME_ACTIVE_HIGH             1U
#define ARM_X_HOMING_SPEED_MM_S           8.0f  /* 快速搜索（须 >5.4mm/s，避开堵转转速阈值） */
#define ARM_X_HOMING_SLOW_MM_S            3.0f  /* 二次逼近 */
#define ARM_X_HOMING_DIR_SIGN              -1    /* 朝开关方向（开关改到另一侧，回零方向翻转） */
#define ARM_X_HOME_BACKOFF_MM             2.0f
#define ARM_X_HOMING_MAX_MM             100.0f  /* X 轴行程 80mm，留余量 */
#define ARM_X_ZERO_OFFSET_MM              0.5f  /* 触发后退 0.5mm 再清零 */

/* X 轴第二个限位（另一侧，作反向限位保护）：PC4，高电平触发 */
#define ARM_X_LIMIT_SWITCH_ENABLE          1U
#define ARM_X_LIMIT_PORT                GPIOC
#define ARM_X_LIMIT_PIN            GPIO_PIN_4
#define ARM_X_LIMIT_ACTIVE_HIGH            1U

/* Z 轴反向限位（PC5，高电平触发，内部下拉）——2026-11-14 接入 */
#define ARM_Z_LIMIT_SWITCH_ENABLE          1U
#define ARM_Z_LIMIT_PORT                GPIOC
#define ARM_Z_LIMIT_PIN            GPIO_PIN_5
#define ARM_Z_LIMIT_ACTIVE_HIGH            1U

#endif /* APP_CONFIG_H */
