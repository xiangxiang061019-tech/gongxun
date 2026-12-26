#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

/* 幻尔 HX-30HM 总线舵机驱动（USART6，1 Mbps，8N1）
 *
 * 协议帧：
 *   命令： FF FF | ID | LEN | CMD | DATA... | CHK
 *   应答： FF FF | ID | LEN | ERR | DATA... | CHK
 *   其中 LEN = 1(CMD/ERR) + 数据长度 + 1(CHK)
 *   CHK  = ~(ID + LEN + CMD/ERR + DATA...) & 0xFF
 *
 * 关键寄存器：
 *   0x28(40) 力矩使能  0x2A(42) 目标位置(0~4095=0~360°)
 *   0x2E(46) 目标速度  0x38(56) 当前位置(只读)
 */

#define SERVO_CMD_PING        0x01U
#define SERVO_CMD_READ        0x02U
#define SERVO_CMD_WRITE       0x03U

#define SERVO_REG_TORQUE_EN   40U
#define SERVO_REG_GOAL_POS    42U
#define SERVO_REG_GOAL_SPEED  46U
#define SERVO_REG_POSITION    56U
#define SERVO_REG_SPEED       58U  /* 当前速度 步/s，bit10 方向 */
#define SERVO_REG_LOAD        60U  /* 当前负载 0.001，bit10 方向 */
#define SERVO_REG_VOLTAGE     62U  /* 0.1V */
#define SERVO_REG_TEMP        63U  /* ℃ */
#define SERVO_REG_ERR_STATUS  65U  /* 错误状态位 */
#define SERVO_REG_MOVING      66U  /* 1=运动中 */
#define SERVO_REG_CURRENT     69U  /* 当前电流 1mA */

#define SERVO_BROADCAST_ID    0xFEU
#define SERVO_POS_MAX         4095U /* 0~360° */
#define SERVO_TORQUE_MIDPOINT 0x80U /* 飞特协议：写 0x80 到 TORQUE_EN 将当前物理位置设为 2048 中位 */

#define SERVO_CAL_POINT_CLOSED 0U
#define SERVO_CAL_POINT_CENTER 1U
#define SERVO_CAL_POINT_OPEN   2U
#define SERVO_CAL_POINT_COUNT  3U
#define SERVO_CAL_POINT_MASK   ((1U << SERVO_CAL_POINT_COUNT) - 1U)

/* Calibration result and error codes are copied into the 0x89 status frame. */
#define SERVO_CAL_RESULT_NONE      0U
#define SERVO_CAL_RESULT_ENTERED   1U
#define SERVO_CAL_RESULT_EXITED    2U
#define SERVO_CAL_RESULT_CAPTURED  3U
#define SERVO_CAL_RESULT_RESTORED  4U
#define SERVO_CAL_RESULT_APPLIED   5U
#define SERVO_CAL_RESULT_CLEARED   6U
#define SERVO_CAL_RESULT_REJECTED  7U
#define SERVO_CAL_RESULT_TORQUE    8U

#define SERVO_CAL_ERROR_NONE       0U
#define SERVO_CAL_ERROR_MODE       1U
#define SERVO_CAL_ERROR_POSITION   2U
#define SERVO_CAL_ERROR_STALE      3U
#define SERVO_CAL_ERROR_MOVING     4U
#define SERVO_CAL_ERROR_ORDER      5U
#define SERVO_CAL_ERROR_SLOT       6U
#define SERVO_CAL_ERROR_RANGE      7U

typedef struct
{
    uint16_t current_raw;
    uint16_t closed_raw;
    uint16_t center_raw;
    uint16_t open_raw;
    uint16_t position_age_ms;
    uint8_t  active;
    uint8_t  valid;
    uint8_t  captured_mask;
    uint8_t  last_result;
    uint8_t  last_error;
    uint8_t  torque_enabled;
    uint8_t  point_order; /* 0 unknown, 1 closed<center<open, 2 reverse */
} servo_calibration_status_t;

/* 初始化：把 USART6 重新配置为舵机波特率并启动接收 */
/* 启动独立舵机任务（20ms 周期，独占 USART6） */
void servo_task(void *argument);
/* 周期调用（chassis 任务里 20ms 一次）：处理收发状态机 */

/* 下发目标位置；pos 0~4095，speed 单位按舵机说明书（0 表示不限），time_ms 预留 */
uint8_t servo_set_position(uint16_t pos, uint16_t speed, uint16_t time_ms);
/* 控制同总线其它 ID 总线舵机（如车载储料转盘 ID=2） */
uint8_t servo_set_aux_position(uint8_t id, uint16_t pos, uint16_t speed, uint16_t time_ms);

/* Manual calibration can release the servo before the operator moves it. */
void servo_set_torque(uint8_t enabled);
void servo_calibrate_midpoint(void);
uint8_t servo_get_torque_enabled(void);

/* Capture closed/center/open raw positions from live servo feedback. */
void servo_calibration_enter(void);
void servo_calibration_exit(void);
uint8_t servo_calibration_capture(uint8_t point);
/* Restore points captured or persisted by the upper computer. */
uint8_t servo_calibration_set_points(uint8_t mask, uint16_t closed_raw,
                                     uint16_t center_raw, uint16_t open_raw);
uint8_t servo_calibration_apply(uint8_t point, uint16_t speed);
void servo_calibration_clear(void);
void servo_calibration_reject(uint8_t error);
void servo_calibration_get_status(servo_calibration_status_t *out);

/* 取缓存的位置；返回 1 表示数据有效 */
uint8_t servo_get_position(uint16_t *pos, uint32_t *age_ms);
/* 连接状态：online=1 表示最近有应答；error_last 为最近一次应答的错误字节 */
void servo_get_status(uint8_t *online, uint8_t *error_last);
/* 收发帧计数（排查通信用） */
void servo_get_counters(uint16_t *tx, uint16_t *rx);
/* 当前使用的波特率（自动探测用） */
uint32_t servo_get_baud(void);
/* 原始接收统计：总字节数 + 最后一个字节 */
void servo_get_raw(uint16_t *bytes, uint8_t *last);
/* 运行时设置舵机 ID / 波特率（扫描用） */
void servo_set_id(uint8_t id);
void servo_reset_counters(void);
/* 快速切波特率（直接写 BRR，不做 DeInit） */
void servo_set_baud_fast(uint32_t baud);
/* 供 main.c 的 HAL_UART_ErrorCallback（USART6 分支）调用：清错误并重启 DMA 接收 */
void servo_rx_error(void);
/* 由 main.c 的 HAL_UARTEx_RxEventCallback（USART6 分支）调用 */
void servo_rx_chunk(uint16_t size);

/* 立即发一次 PING（异步） */
void servo_tx_complete(void);
void servo_tx_aborted(void);
void servo_rx_aborted(void);

/* 遥测数据结构 */
typedef struct
{
    uint16_t position;   /* 0~4095 */
    int16_t  speed;      /* 步/s（bit10 为方向） */
    int16_t  load;       /* 0.001（bit10 为方向） */
    uint16_t current_ma; /* 1mA */
    uint8_t  voltage;    /* 0.1V */
    uint8_t  temperature;/* ℃ */
    uint8_t  err_status; /* 0x41 错误位 */
    uint8_t  moving;     /* 1=运动中 */
    uint8_t  valid;
    uint32_t age_ms;
} servo_telemetry_t;

/* 取遥测数据；返回 1 表示有效 */
uint8_t servo_get_telemetry(servo_telemetry_t *out);

/* 角度零点：把当前位置记为 0°，之后回读/命令按角度换算 */
void servo_set_zero_now(void);
/* 取零点 raw；返回 1 表示已设置 */
uint8_t servo_get_zero(uint16_t *raw);
/* 相对零点的角度 ×10（0.1° 单位，int16） */
int16_t servo_get_rel_deg_x10(void);

#endif /* SERVO_H */
