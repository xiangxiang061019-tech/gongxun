#ifndef ARM_H
#define ARM_H

#include <stdint.h>

/* 机械臂轴映射（用户确认）：
 *   axis0 = 升降轴（Z），电机地址 5
 *   axis1 = X 轴（伸缩），电机地址 6
 *   axis2 预留给转台
 */

#define ARM_AXIS_Z          0U /* 升降轴 */
#define ARM_AXIS_X          1U /* X 轴（伸缩） */

/* 轴状态机 */
#define ARM_STATE_INIT      0U /* 初始化/使能 */
#define ARM_STATE_HOMING    1U /* 回零中 */
#define ARM_STATE_READY     2U /* 就绪 */
#define ARM_STATE_MOVING    3U /* 绝对定位中 */
#define ARM_STATE_FAULT     4U /* 故障，需 CLEAR_FAULT */
#define ARM_STATE_OFFLINE   5U /* 该轴电机不在线 */
#define ARM_STATE_TRAVEL    7U /* 行程校准 */
#define ARM_STATE_JOG       6U /* 手动点动中 */

/* 故障码 */
#define ARM_FAULT_NONE      0U
#define ARM_FAULT_TIMEOUT   1U /* 动作超时 */
#define ARM_FAULT_MOTOR     2U /* 总线交换失败 / 电机不应答 */
#define ARM_FAULT_LIMIT     3U /* 目标超软限位（当前是钳位，不报错） */
#define ARM_FAULT_ABORTED   4U /* 被 STOP 中止 */

/* 轴标志位 */
#define ARM_FLAG_HOMED        0x01U
#define ARM_FLAG_MOVING       0x02U
#define ARM_FLAG_ARRIVED      0x04U
#define ARM_FLAG_HOME_ACTIVE  0x08U
#define ARM_FLAG_MOTOR_OK     0x10U
#define ARM_FLAG_SW_EDGE      0x40U
#define ARM_FLAG_LIMIT_SW     0x80U /* 另一侧限位开关当前有效（反向限位保护） */ /* 自本次回零开始捕获到过开关边沿（中断锁存） */
#define ARM_FLAG_SW_RAW       0x20U /* 原点开关引脚原始电平（1=高），与有效极性无关 */

/* 下行动作码（0x05 帧 payload[0]） */
#define ARM_CMD_HOME          1U /* 回零（无开关时 = 当前位置设为零） */
#define ARM_CMD_MOVE_ABS      2U /* 绝对定位到 payload[4..7]（0.01mm） */
#define ARM_CMD_STOP          3U /* 立即停止 */
#define ARM_CMD_CLEAR_FAULT   4U /* 清故障 */
#define ARM_CMD_SET_ZERO      5U /* 把当前位置设为零（软原点） */
#define ARM_CMD_JOG           6U /* 手动点动：payload[4..7] 为带符号增量（0.01mm） */
#define ARM_CMD_TRAVEL_TEST   8U /* 行程校准：朝另一端限位慢速走，碰到即停 */
#define ARM_CMD_SET_MM_PER_REV 12U /* 行程校准：设置 mm/rev（target=mm/rev*100） */
#define ARM_CMD_SET_MAX_MM    13U /* 行程校准：设置软上限（target=mm*100） */
#define ARM_CMD_CLEAR_PROTECT 7U /* 只发 0x0E 0x52 解除堵转保护，不改变状态 */

typedef struct
{
    uint8_t state;          /* ARM_STATE_* */
    uint8_t fault;          /* ARM_FAULT_* */
    uint8_t flags;          /* ARM_FLAG_* */
    uint8_t axis;           /* 轴号 */
    uint8_t addr;           /* 该轴电机地址 */
    float position_mm;      /* 当前位置 mm */
    float target_mm;        /* 目标位置 mm */
    int32_t position_tenths;/* 驱动器原始位置 0.1° */
    uint8_t sw_home_enabled; /* 回零开关是否已配置 */
    uint8_t lim_enabled;     /* 反向限位开关是否已配置 */
    uint8_t lim_raw;         /* 反向限位引脚原始电平（1=高，调试用） */
    float move_speed_mm_s;  /* 本次运动使用的速度 */
    float move_accel_mm_s2; /* 本次运动使用的加速度 */
    uint8_t last_reject;    /* 最近一次命令被拒绝的原因（0=无，1=未回零，2=状态不允许，3=队列满） */
    float mm_per_rev;       /* 当前使用的 mm/rev（可运行时校准） */
    float max_mm;           /* 当前软上限（可运行时设定） */
} arm_status_t;

uint8_t arm_init(void);
/* 启动独立机械臂任务（10ms 周期） */
void arm_task(void *argument);
void arm_poll(uint32_t now_ms);
/* 是否有任一轴在回零/定位（底盘应让路） */
uint8_t arm_is_busy(void);
/* 取某轴状态；轴号非法返回 0 */
uint8_t arm_get_status(uint8_t axis, arm_status_t *status);
/* 每轴命令队列当前待执行条数（诊断用） */
uint8_t arm_get_cmd_queue_count(uint8_t axis);
/* 0x05 帧解析后调用；target_0p01mm 单位 0.01mm */
#define ARM_MULTI_MAX_AXES 3U

typedef struct
{
    uint8_t count;
    struct
    {
        uint8_t axis;
        int32_t target_0p01mm;
        uint16_t speed_0p1mm_s;
        uint16_t accel_mm_s2;
    } item[ARM_MULTI_MAX_AXES];
} arm_multi_cmd_t;

void arm_command_multi(const arm_multi_cmd_t *cmd);

void arm_command(uint8_t op, uint8_t axis, int32_t target_0p01mm,
                 uint16_t speed_0p1mm_s, uint16_t accel_mm_s2);

#endif /* ARM_H */
