/* 机械臂控制（X 固件，0.1° 位置模式）—— 双轴 + Z 轴限位开关
 *
 * 轴映射：axis0 = 升降轴（电机 5，PA12 下端原点 / PC5 上端限位），axis1 = X 伸缩轴（电机 6）。
 * 位置换算：驱动器单位 0.1°，每电机转一圈 = mm_per_rev 毫米（待标定）。
 *
 * 安全策略：
 *   1) 上电不自动回零：初始化完成只到 READY(未回零)，必须收到 HOME 命令才运动；
 *   2) MOVE_ABS 要求该轴已回零（homed=1），否则忽略；
 *   3) 离线轴每 2s 自动重试初始化，电机上电后自动恢复。
 *
 * 回零：
 *   - 有开关的轴：先脱离开关 → 快速逼近 → 退开 backoff → 慢速二次逼近 →
 *     在触发位置清零（0x0A 0x6D），这样重复性最好；
 *   - 无开关的轴：当前位置直接设为零（软原点）。
 *
 * 所有总线读写都走 X42S 的异步缓存：本文件不阻塞、不直接操作 USART3。
 */

#include "arm/arm_control.h"
#include "config/config_app.h"
#include "safety/safety_monitor.h"
#include "cmsis_os.h"
#include "motor_bus/motor_bus_x42s.h"
#include "main.h"
#include "system/system_timing.h"

#include <string.h>

/* 前向声明（开关相关函数在文件后部定义，回零状态机先用到） */
static uint8_t arm_switch_raw(uint8_t axis);
static uint8_t arm_switch_active(uint8_t axis);
static uint8_t arm_switch_trigger(uint8_t axis);
static uint8_t arm_issue_move_sync(uint8_t axis);
static uint8_t arm_limit_raw(uint8_t axis);
static uint8_t arm_limit_active(uint8_t axis);

#define ARM_TENTHS_PER_REV     3600.0f
#define ARM_INIT_SETTLE_MS      200U
#define ARM_INIT_PROBE_MS      1000U
#define ARM_OFFLINE_RETRY_MS   2000U
#define ARM_HOMING_TIMEOUT_MS 60000U
#define ARM_ESCAPE_TIMEOUT_MS  5000U
#define ARM_ZERO_WAIT_MS        800U
#define ARM_ZERO_RETRY_MS       150U
#define ARM_ZERO_TOL_TENTHS      30 /* ±3° 内认为已归零 */

typedef struct
{
    uint8_t addr;
    int8_t dir_sign;
    float mm_per_rev;
    float min_mm;
    float max_mm;
    float speed_mm_s;
    float accel_mm_s2;
    uint8_t sw_enabled;
    GPIO_TypeDef *sw_port;
    uint16_t sw_pin;
    uint8_t sw_active_high;
    int8_t home_dir_sign;
    float home_speed_mm_s;
    float home_slow_mm_s;
    float backoff_mm;
    float home_max_mm;
    float zero_offset_mm;
    uint8_t lim_enabled;
    GPIO_TypeDef *lim_port;
    uint16_t lim_pin;
    uint8_t lim_active_high;
} arm_axis_cfg_t;

static float g_mpr[ARM_AXIS_COUNT];
static float g_max_mm[ARM_AXIS_COUNT]; /* 运行时软上限（默认取配置，可被 0x05 op=13 覆盖） */

static const arm_axis_cfg_t g_cfg[ARM_AXIS_COUNT] =
{
    { /* axis0：升降轴 Z，电机 5，PA12 限位（高电平触发） */
      ARM_Z_MOTOR_ADDR, (int8_t)ARM_Z_DIR_SIGN, ARM_Z_MM_PER_REV,
      ARM_Z_MIN_MM, ARM_Z_MAX_MM, ARM_Z_SPEED_MM_S, ARM_Z_ACCEL_MM_S2,
      (uint8_t)ARM_Z_HOME_SWITCH_ENABLE, ARM_Z_HOME_PORT, ARM_Z_HOME_PIN,
      (uint8_t)ARM_Z_HOME_ACTIVE_HIGH, (int8_t)ARM_Z_HOMING_DIR_SIGN,
      ARM_Z_HOMING_SPEED_MM_S, ARM_Z_HOMING_SLOW_MM_S, ARM_Z_HOME_BACKOFF_MM,
      ARM_Z_HOMING_MAX_MM, ARM_Z_ZERO_OFFSET_MM,
      (uint8_t)ARM_Z_LIMIT_SWITCH_ENABLE, ARM_Z_LIMIT_PORT, ARM_Z_LIMIT_PIN,
      (uint8_t)ARM_Z_LIMIT_ACTIVE_HIGH },
    { /* axis1：X 伸缩轴，电机 6，PA11 限位（高电平触发） */
      ARM_X_MOTOR_ADDR, (int8_t)ARM_X_DIR_SIGN, ARM_X_MM_PER_REV,
      ARM_X_MIN_MM, ARM_X_MAX_MM, ARM_X_SPEED_MM_S, ARM_X_ACCEL_MM_S2,
      (uint8_t)ARM_X_HOME_SWITCH_ENABLE, ARM_X_HOME_PORT, ARM_X_HOME_PIN,
      (uint8_t)ARM_X_HOME_ACTIVE_HIGH, (int8_t)ARM_X_HOMING_DIR_SIGN,
      ARM_X_HOMING_SPEED_MM_S, ARM_X_HOMING_SLOW_MM_S, ARM_X_HOME_BACKOFF_MM,
      ARM_X_HOMING_MAX_MM, ARM_X_ZERO_OFFSET_MM,
      (uint8_t)ARM_X_LIMIT_SWITCH_ENABLE, ARM_X_LIMIT_PORT, ARM_X_LIMIT_PIN,
      (uint8_t)ARM_X_LIMIT_ACTIVE_HIGH }
};

typedef struct
{
    uint8_t state;
    uint8_t fault;
    uint8_t flags;
    uint8_t homed;
    uint8_t init_stage;
    uint8_t move_issued;
    uint8_t zero_pending;
    uint8_t homing_stage;
    uint8_t stage_started;
    uint8_t pending;
    uint8_t pending_op;
    int32_t pending_target;
    int32_t pos_tenths;
    float pos_mm;
    float target_mm;
    uint32_t init_ms;
    uint32_t next_pos_ms;
    uint32_t next_arrive_ms;
    uint32_t deadline_ms;
    uint32_t stage_ms;
    uint32_t backoff_ms;
    uint32_t jog_until_ms;
    int32_t jog_delta;
    uint8_t jog_started;
    uint8_t travel_started;
    uint32_t travel_deadline_ms;
    uint8_t sw_stable;
    uint8_t sw_count;
    uint8_t want_home;
    int8_t home_dir;
    uint8_t home_dir_retry;
    uint8_t home_start_pressed;
    uint8_t home_start_lim;
    volatile uint8_t sw_isr_level;
    volatile uint32_t sw_isr_edges;
    uint32_t stage_edges;
    uint32_t homing_start_edges;
    volatile uint32_t lim_edges;
    uint8_t lim_stable;
    uint8_t lim_count;
    int32_t zero_raw;
    float move_speed_mm_s;         /* 本次运动速度 */
    float move_accel_mm_s2;        /* 本次运动加速度 */
    int16_t req_speed_0p1;         /* 命令里带的速度（0=用默认） */
    uint16_t req_accel_mm_s2;      /* 命令里带的加速度（0=用默认） */             /* 零点对应的驱动器原始位置（0.1°） */
    uint32_t zero_deadline_ms;
    uint32_t last_clear_ms;
    uint8_t last_reject;           /* 最近一次命令拒绝原因 */
    volatile uint8_t lim_isr_pending; /* EXTI 检测到反向限位：立即停车 */
} arm_axis_rt_t;

static arm_axis_rt_t g[ARM_AXIS_COUNT];

/* ---------------- 开关 / 总线读取 ---------------- */

/* 原始电平（未消抖） */
static uint8_t arm_switch_raw(uint8_t axis)
{
    GPIO_PinState s;

    if (g_cfg[axis].sw_enabled == 0U)
        return 0U;
    s = HAL_GPIO_ReadPin(g_cfg[axis].sw_port, g_cfg[axis].sw_pin);
    if (g_cfg[axis].sw_active_high != 0U)
        return (s == GPIO_PIN_SET) ? 1U : 0U;
    return (s == GPIO_PIN_RESET) ? 1U : 0U;
}

/* 消抖后的开关状态：连续 2 拍(40ms) 一致才认为变化（限位线有噪声） */
static uint8_t arm_switch_active(uint8_t axis)
{
    return g[axis].sw_stable;
}

/* 另一侧限位开关（反向限位保护） */
static uint8_t arm_limit_raw(uint8_t axis)
{
    GPIO_PinState s;

    if (g_cfg[axis].lim_enabled == 0U)
        return 0U;
    s = HAL_GPIO_ReadPin(g_cfg[axis].lim_port, g_cfg[axis].lim_pin);
    if (g_cfg[axis].lim_active_high != 0U)
        return (s == GPIO_PIN_SET) ? 1U : 0U;
    return (s == GPIO_PIN_RESET) ? 1U : 0U;
}

static uint8_t arm_limit_active(uint8_t axis)
{
    return g[axis].lim_stable;
}

static uint8_t arm_cache_position(uint8_t addr, int32_t *tenths, uint32_t max_age_ms)
{
    uint32_t age = 0U;

    if (motor_bus_x42s_get_position(addr, tenths, &age) == 0U)
    {
        (void)motor_bus_x42s_request_position(addr);
        return 0U;
    }
    if (age > max_age_ms)
    {
        (void)motor_bus_x42s_request_position(addr);
        return 0U;
    }
    return 1U;
}

static uint8_t arm_cache_status(uint8_t addr, uint8_t *flags, uint32_t max_age_ms)
{
    uint32_t age = 0U;

    if (motor_bus_x42s_get_status_flags(addr, flags, &age) == 0U)
    {
        (void)motor_bus_x42s_request_status(addr);
        return 0U;
    }
    if (age > max_age_ms)
    {
        (void)motor_bus_x42s_request_status(addr);
        return 0U;
    }
    return 1U;
}

/* ---------------- 单位换算 ---------------- */

static int32_t arm_mm_to_tenths(uint8_t axis, float mm)
{
    float v = mm * ARM_TENTHS_PER_REV / g_mpr[axis];
    v *= (float)g_cfg[axis].dir_sign;
    return (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static float arm_tenths_to_mm(uint8_t axis, int32_t tenths)
{
    return (float)tenths / ARM_TENTHS_PER_REV * g_mpr[axis] *
           (float)g_cfg[axis].dir_sign;
}

/* ---------------- 动作下发 ---------------- */

static uint16_t arm_mm_s_to_rpm(uint8_t axis, float mm_s)
{
    float rpm_f = mm_s / g_mpr[axis] * 60.0f;
    if (rpm_f < 1.0f)
        rpm_f = 1.0f;
    if (rpm_f > 3000.0f)
        rpm_f = 3000.0f;
    return (uint16_t)(rpm_f + 0.5f);
}

static void arm_jog_mm_s(uint8_t axis, float signed_mm_s)
{
    uint16_t rpm = arm_mm_s_to_rpm(axis, signed_mm_s < 0.0f ? -signed_mm_s : signed_mm_s);
    int16_t signed_rpm = (signed_mm_s < 0.0f) ? (int16_t)-(int32_t)rpm : (int16_t)rpm;
    (void)motor_bus_x42s_set_velocity(g_cfg[axis].addr, signed_rpm, 200U, 0U);
}

static uint8_t arm_issue_move(uint8_t axis)
{
    uint8_t addr = g_cfg[axis].addr;
    int32_t tenths = g[axis].zero_raw + arm_mm_to_tenths(axis, g[axis].target_mm);
    float speed_mm_s = (g[axis].move_speed_mm_s > 0.0f) ? g[axis].move_speed_mm_s
                                                         : g_cfg[axis].speed_mm_s;
    float accel_mm_s2 = (g[axis].move_accel_mm_s2 > 0.0f) ? g[axis].move_accel_mm_s2
                                                          : g_cfg[axis].accel_mm_s2;
    uint16_t rpm = arm_mm_s_to_rpm(axis, speed_mm_s);
    float acc_f = accel_mm_s2 / g_mpr[axis] * 60.0f;
    uint16_t acc;

    if (acc_f < 1.0f)
        acc_f = 1.0f;
    if (acc_f > 65535.0f)
        acc_f = 65535.0f;
    acc = (uint16_t)(acc_f + 0.5f);

    return motor_bus_x42s_set_position(addr, tenths, rpm, acc, acc, 1U, 0U) == HAL_OK
               ? 1U
               : 0U;
}

/* ── 命令队列（每个轴一条）：链路任务/上位机投递，armTask 消费，保证命令不覆盖 ── */
typedef struct
{
    uint8_t op;
    int32_t target_0p01mm;
    int16_t speed_0p1mm_s;
    uint16_t accel_mm_s2;
} arm_cmd_item_t;

#define ARM_CMD_QUEUE_DEPTH 8U
static osMessageQueueId_t arm_cmd_q[ARM_AXIS_COUNT];
static volatile uint32_t arm_cmd_dropped;
static osMessageQueueId_t arm_multi_q;  /* 多轴命令队列：链路任务投递，armTask 消费 */

/* 多轴联动：所有轴先下发带同步标志的位置帧，再广播 FF 66 同步启动 */
static void arm_run_multi(const arm_multi_cmd_t *cmd)
{
    uint8_t i;
    uint32_t now;

    if (cmd == NULL || cmd->count == 0U || cmd->count > ARM_MULTI_MAX_AXES)
        return;
    for (i = 0U; i < cmd->count; ++i)
    {
        uint8_t a = cmd->item[i].axis;
        if (a >= ARM_AXIS_COUNT || g[a].state != ARM_STATE_READY || g[a].homed == 0U)
            return; /* 任一轴未就绪就不动，避免半路动作 */
    }
    now = HAL_GetTick();
    for (i = 0U; i < cmd->count; ++i)
    {
        uint8_t a = cmd->item[i].axis;
        float mm = (float)cmd->item[i].target_0p01mm / 100.0f;
        if (mm < g_cfg[a].min_mm)
            mm = g_cfg[a].min_mm;
        if (mm > g_max_mm[a])
            mm = g_max_mm[a];
        g[a].target_mm = mm;
        g[a].move_speed_mm_s = (cmd->item[i].speed_0p1mm_s > 0U)
                                 ? (float)cmd->item[i].speed_0p1mm_s / 10.0f
                                 : g_cfg[a].speed_mm_s;
        g[a].move_accel_mm_s2 = (cmd->item[i].accel_mm_s2 > 0U)
                                 ? (float)cmd->item[i].accel_mm_s2
                                 : g_cfg[a].accel_mm_s2;
        g[a].move_issued = 0U;   /* 交给 MOVING 分支用已验证的单轴路径下发 */
        g[a].flags &= (uint8_t)~ARM_FLAG_ARRIVED;
        g[a].flags |= ARM_FLAG_MOVING;
        g[a].state = ARM_STATE_MOVING;
    }
    /* 两个轴在同一拍里依次进入 MOVING，FD 帧由 arm_poll 循环连续下发（间隔 <1ms） */
}

/* 多轴联动用：发带同步标志的位置帧（最后统一 FF 66 启动） */
static uint8_t arm_issue_move_sync(uint8_t axis)
{
    uint8_t addr = g_cfg[axis].addr;
    int32_t tenths = g[axis].zero_raw + arm_mm_to_tenths(axis, g[axis].target_mm);
    float speed_mm_s = (g[axis].move_speed_mm_s > 0.0f) ? g[axis].move_speed_mm_s
                                                          : g_cfg[axis].speed_mm_s;
    float accel_mm_s2 = (g[axis].move_accel_mm_s2 > 0.0f) ? g[axis].move_accel_mm_s2
                                                           : g_cfg[axis].accel_mm_s2;
    uint16_t rpm = arm_mm_s_to_rpm(axis, speed_mm_s);
    float acc_f = accel_mm_s2 / g_mpr[axis] * 60.0f;
    uint16_t acc;

    if (acc_f < 1.0f)
        acc_f = 1.0f;
    if (acc_f > 65535.0f)
        acc_f = 65535.0f;
    acc = (uint16_t)(acc_f + 0.5f);
    /* synchronized=0：立即执行（FF66 同步在当前驱动器固件上未生效） */
    return motor_bus_x42s_set_position(addr, tenths, rpm, acc, acc, 1U, 0U) == HAL_OK ? 1U : 0U;
}

static void arm_issue_stop(uint8_t axis)
{
    (void)motor_bus_x42s_stop(g_cfg[axis].addr, 0U);
}

static void arm_request_zero(uint8_t axis)
{
    (void)motor_bus_x42s_clear_position(g_cfg[axis].addr);
    motor_bus_x42s_invalidate_position(g_cfg[axis].addr);
}

static void arm_zero_check(uint8_t axis, uint32_t now_ms)
{
    int32_t pos = 0;

    (void)motor_bus_x42s_request_position(g_cfg[axis].addr);
    if ((uint32_t)(now_ms - g[axis].last_clear_ms) >= ARM_ZERO_RETRY_MS)
    {
        arm_request_zero(axis);
        g[axis].last_clear_ms = now_ms;
    }
    if (arm_cache_position(g_cfg[axis].addr, &pos, 200U) != 0U &&
        pos <= ARM_ZERO_TOL_TENTHS && pos >= -ARM_ZERO_TOL_TENTHS)
    {
        g[axis].pos_tenths = pos;
        g[axis].zero_raw = pos;
        g[axis].pos_mm = 0.0f;
        g[axis].zero_pending = 0U;
        g[axis].homed = 1U;
        g[axis].fault = ARM_FAULT_NONE;
        g[axis].flags |= ARM_FLAG_HOMED;
        g[axis].flags &= (uint8_t)~(ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
        g[axis].state = ARM_STATE_READY;
        g[axis].next_pos_ms = now_ms;
    }
    else if ((int32_t)(now_ms - g[axis].zero_deadline_ms) >= 0)
    {
        g[axis].zero_pending = 0U;
        g[axis].fault = ARM_FAULT_MOTOR;
        g[axis].state = ARM_STATE_FAULT;
    }
}


/* 在当前位置清零（已在开关上时直接调用，不产生运动） */
static void arm_start_zero_now(uint8_t axis, uint32_t now_ms)
{
    arm_request_zero(axis);
    g[axis].zero_pending = 1U;
    g[axis].last_clear_ms = now_ms;
    g[axis].zero_deadline_ms = now_ms + ARM_ZERO_WAIT_MS;
    g[axis].homing_stage = 2U;
}
static void arm_start_homing(uint8_t axis, uint32_t now_ms)
{
    g[axis].home_dir = g_cfg[axis].home_dir_sign;
    g[axis].home_dir_retry = 0U;
    g[axis].homing_start_edges = g[axis].sw_isr_edges;
    g[axis].state = ARM_STATE_HOMING;
    g[axis].zero_pending = 0U;
    g[axis].homing_stage = 0U;
    g[axis].stage_started = 0U;
    g[axis].stage_ms = now_ms;
    g[axis].flags &= (uint8_t)~(ARM_FLAG_ARRIVED | ARM_FLAG_MOVING);
    g[axis].deadline_ms = now_ms + ARM_HOMING_TIMEOUT_MS;
}

/* ---------------- 单轴状态机 ---------------- */

static void arm_poll_axis(uint8_t axis, uint32_t now_ms)
{
    uint8_t addr = g_cfg[axis].addr;
    int32_t pos = 0;
    uint8_t mf = 0U;

    /* 每拍刷新原点开关：消抖后置 bit3 = 开关当前有效 */
    if (g_cfg[axis].sw_enabled != 0U)
    {
        uint8_t raw = arm_switch_raw(axis);
        if (raw != 0U)
            g[axis].flags |= ARM_FLAG_SW_RAW;
        else
            g[axis].flags &= (uint8_t)~ARM_FLAG_SW_RAW;
        if (raw == g[axis].sw_stable)
            g[axis].sw_count = 0U;
        else if (++g[axis].sw_count >= 3U)
        {
            g[axis].sw_stable = raw;
            g[axis].sw_count = 0U;
        }
        if (g[axis].sw_stable != 0U)
            g[axis].flags |= ARM_FLAG_HOME_ACTIVE;
        else
            g[axis].flags &= (uint8_t)~ARM_FLAG_HOME_ACTIVE;
        if (g[axis].sw_isr_edges != g[axis].homing_start_edges)
            g[axis].flags |= ARM_FLAG_SW_EDGE;
        else
            g[axis].flags &= (uint8_t)~ARM_FLAG_SW_EDGE;
    }

    /* 另一侧限位（反向限位保护）：EXTI 已置 pending 时立即停车，
     * 否则按 3 次消抖判定（防止电机线噪声误触发）。 */
    if (g_cfg[axis].lim_enabled != 0U && g[axis].lim_isr_pending != 0U)
    {
        if (arm_limit_raw(axis) != 0U)
        {
            g[axis].lim_isr_pending = 0U;
            g[axis].flags |= ARM_FLAG_LIMIT_SW;
            if (g[axis].state == ARM_STATE_MOVING || g[axis].state == ARM_STATE_JOG ||
                g[axis].state == ARM_STATE_HOMING)
            {
                arm_issue_stop(axis);
                g[axis].move_issued = 0U;
                g[axis].jog_started = 0U;
                g[axis].zero_pending = 0U;
                g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[axis].fault = ARM_FAULT_LIMIT;
                g[axis].state = ARM_STATE_FAULT;
            }
        }
        else
        {
            g[axis].lim_isr_pending = 0U;
        }
    }
    if (g_cfg[axis].lim_enabled != 0U)
    {
        uint8_t lim = arm_limit_raw(axis);
        if (lim == g[axis].lim_stable)
            g[axis].lim_count = 0U;
        else if (++g[axis].lim_count >= 3U)
        {
            g[axis].lim_stable = lim;
            g[axis].lim_count = 0U;
        }
        if (g[axis].lim_stable != 0U)
            g[axis].flags |= ARM_FLAG_LIMIT_SW;
        else
            g[axis].flags &= (uint8_t)~ARM_FLAG_LIMIT_SW;
        if (g[axis].lim_stable != 0U &&
            (g[axis].state == ARM_STATE_MOVING || g[axis].state == ARM_STATE_JOG ||
             (g[axis].state == ARM_STATE_HOMING && g[axis].home_start_lim == 0U)))
        {
            arm_issue_stop(axis);
            g[axis].move_issued = 0U;
            g[axis].jog_started = 0U;
            g[axis].zero_pending = 0U;
            g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
            g[axis].fault = ARM_FAULT_LIMIT;
            g[axis].state = ARM_STATE_FAULT;
        }
    }

    switch (g[axis].state)
    {
    case ARM_STATE_INIT:
        if (g[axis].init_stage == 0U)
        {
            /* 去阻塞初始化：只投递异步帧，由总线任务仲裁发送；
             * 不再从 armTask 里等待信号量（避免实时状态机被阻塞）。 */
            (void)motor_bus_x42s_clear_protection(addr);
            (void)motor_bus_x42s_stop(addr, 0U);
            (void)motor_bus_x42s_set_ctrl_mode(addr, MOTOR_BUS_X42S_CTRL_MODE, 0U);
            (void)motor_bus_x42s_enable(addr, 1U, 0U);
            g[axis].init_ms = now_ms;
            g[axis].init_stage = 1U;
        }
        else if (g[axis].init_stage == 1U)
        {
            if ((uint32_t)(now_ms - g[axis].init_ms) >= ARM_INIT_SETTLE_MS)
            {
                (void)motor_bus_x42s_request_position(addr);
                g[axis].init_ms = now_ms;
                g[axis].init_stage = 2U;
            }
        }
        else
        {
            (void)motor_bus_x42s_request_position(addr);
            if (arm_cache_position(addr, &pos, 500U) != 0U)
            {
                g[axis].flags |= ARM_FLAG_MOTOR_OK;
                g[axis].homed = 0U;
                g[axis].flags &= (uint8_t)~ARM_FLAG_HOMED;
                g[axis].pos_tenths = pos;
                g[axis].pos_mm = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
                g[axis].target_mm = g[axis].pos_mm;
                g[axis].next_pos_ms = now_ms;
                if (g[axis].want_home != 0U)
                {
                    g[axis].want_home = 0U;
                    arm_start_homing(axis, now_ms);
                }
                else
                {
                    /* 安全：上电不自动回零，等显式 HOME 命令 */
                    g[axis].state = ARM_STATE_READY;
                }
            }
            else if ((uint32_t)(now_ms - g[axis].init_ms) >= ARM_INIT_PROBE_MS)
            {
                g[axis].state = ARM_STATE_OFFLINE;
                g[axis].init_ms = now_ms;
            }
        }
        break;

    case ARM_STATE_OFFLINE:
        /* 电机上电/接线恢复后自动重试初始化 */
        if ((uint32_t)(now_ms - g[axis].init_ms) >= ARM_OFFLINE_RETRY_MS)
        {
            g[axis].state = ARM_STATE_INIT;
            g[axis].init_stage = 0U;
        }
        break;

    case ARM_STATE_HOMING:
        if (g[axis].zero_pending != 0U)
        {
            arm_zero_check(axis, now_ms);
            break;
        }
        if ((int32_t)(now_ms - g[axis].deadline_ms) >= 0)
        {
            arm_issue_stop(axis);
            g[axis].fault = ARM_FAULT_TIMEOUT;
            g[axis].state = ARM_STATE_FAULT;
            break;
        }
        if (g_cfg[axis].sw_enabled == 0U)
        {
            arm_issue_stop(axis);
            arm_request_zero(axis);
            g[axis].zero_pending = 1U;
            g[axis].last_clear_ms = now_ms;
            g[axis].zero_deadline_ms = now_ms + ARM_ZERO_WAIT_MS;
            break;
        }
        /* ---- 有开关：0 判起点 / 1 快速逼近 / 2 退开 / 3 慢速二次逼近 / 4 清零确认 ---- */
        if (g[axis].stage_started == 0U)
        {
            switch (g[axis].homing_stage)
            {
            case 1U:
                g[axis].stage_edges = g[axis].sw_isr_edges;
                arm_jog_mm_s(axis, (float)g[axis].home_dir *
                                         g_cfg[axis].home_speed_mm_s);
                break;
            case 2U:
                arm_jog_mm_s(axis, -(float)g[axis].home_dir *
                                         g_cfg[axis].home_speed_mm_s);
                g[axis].backoff_ms = (uint32_t)(g_cfg[axis].backoff_mm /
                                                g_cfg[axis].home_speed_mm_s * 1000.0f);
                break;
            case 3U:
                g[axis].stage_edges = g[axis].sw_isr_edges;
                arm_jog_mm_s(axis, (float)g[axis].home_dir *
                                         g_cfg[axis].home_slow_mm_s);
                break;
            case 6U: /* 脱开反向限位 */
                arm_jog_mm_s(axis, (float)g[axis].home_dir *
                                         g_cfg[axis].home_speed_mm_s);
                break;
            default:
                break;
            }
            g[axis].stage_started = 1U;
            g[axis].stage_ms = now_ms;
        }
        switch (g[axis].homing_stage)
        {
        case 0U:
            if (g[axis].home_start_pressed != 0U || arm_switch_trigger(axis) != 0U)
            {
                /* 已经在开关上：先退开 zero_offset 再清零，零点不落在弹簧受力点 */
                arm_issue_stop(axis);
                g[axis].homing_stage = 4U;
                g[axis].stage_started = 0U;
            }
            else if (g[axis].home_start_lim != 0U)
            {
                /* 起始位置压在反向限位上：先往回到开关方向走，脱开限位再搜索 */
                g[axis].homing_stage = 6U;
                g[axis].stage_started = 0U;
            }
            else
            {
                g[axis].homing_stage = 1U;
                g[axis].stage_started = 0U;
            }
            break;
        case 1U: /* 快速逼近（>8RPM，不触发堵转判定） */
            if (arm_switch_trigger(axis) != 0U)
            {
                arm_issue_stop(axis);
                g[axis].homing_stage = 2U;
                g[axis].stage_started = 0U;
            }
            else if ((uint32_t)(now_ms - g[axis].stage_ms) >=
                     (uint32_t)(g_cfg[axis].home_max_mm /
                                g_cfg[axis].home_speed_mm_s * 1000.0f))
            {
                arm_issue_stop(axis);
                if (g[axis].home_dir_retry == 0U)
                {
                    /* 搜索行程内没碰到开关：换反方向再搜一次 */
                    g[axis].home_dir_retry = 1U;
                    g[axis].home_dir = (int8_t)-g[axis].home_dir;
                    g[axis].homing_stage = 1U;
                    g[axis].stage_started = 0U;
                }
                else
                {
                    g[axis].fault = ARM_FAULT_LIMIT;
                    g[axis].state = ARM_STATE_FAULT;
                }
            }
            break;
        case 2U: /* 退开 backoff_mm */
            if ((uint32_t)(now_ms - g[axis].stage_ms) >= g[axis].backoff_ms)
            {
                arm_issue_stop(axis);
                g[axis].homing_stage = 3U;
                g[axis].stage_started = 0U;
            }
            break;
        case 3U: /* 慢速二次逼近（行程<=2mm，耗时<2s） */
            if (arm_switch_trigger(axis) != 0U)
            {
                arm_issue_stop(axis);
                g[axis].homing_stage = 4U;
                g[axis].stage_started = 0U;
            }
            else if ((uint32_t)(now_ms - g[axis].stage_ms) >=
                     (uint32_t)((g_cfg[axis].backoff_mm * 2.0f) /
                                g_cfg[axis].home_slow_mm_s * 1000.0f))
            {
                arm_issue_stop(axis);
                g[axis].fault = ARM_FAULT_LIMIT;
                g[axis].state = ARM_STATE_FAULT;
            }
            break;
        case 6U: /* 脱开反向限位：朝回零开关方向走，脱开后开始搜索 */
            if (arm_limit_active(axis) == 0U)
            {
                arm_issue_stop(axis);
                g[axis].homing_stage = 1U;
                g[axis].stage_started = 0U;
            }
            else if ((uint32_t)(now_ms - g[axis].stage_ms) >= 12000U)
            {
                arm_issue_stop(axis);
                g[axis].fault = ARM_FAULT_LIMIT;
                g[axis].state = ARM_STATE_FAULT;
            }
            break;
        case 4U: /* 停稳后向上退 zero_offset_mm，零点落在没有弹簧力的位置 */
            if ((uint32_t)(now_ms - g[axis].stage_ms) >= 250U)
            {
                int32_t off = arm_mm_to_tenths(axis, g_cfg[axis].zero_offset_mm);
                uint16_t rpm = arm_mm_s_to_rpm(axis, g_cfg[axis].home_slow_mm_s);
                float acc_f = g_cfg[axis].accel_mm_s2 / g_mpr[axis] * 60.0f;
                uint16_t acc;
                if (off < 0)
                    off = -off;
                if (g[axis].home_dir > 0)
                    off = -off; /* 远离开关方向 */
                if (acc_f < 1.0f)
                    acc_f = 1.0f;
                if (acc_f > 65535.0f)
                    acc_f = 65535.0f;
                acc = (uint16_t)(acc_f + 0.5f);
                (void)motor_bus_x42s_set_position(g_cfg[axis].addr, off, rpm, acc, acc,
                                          0U, 0U); /* 0 = 相对当前位置移动 */
                motor_bus_x42s_invalidate_position(g_cfg[axis].addr);
                g[axis].homing_stage = 5U;
                g[axis].stage_started = 0U;
            }
            break;
        case 5U: /* 等退让完成再清零 */
            if ((uint32_t)(now_ms - g[axis].stage_ms) >= 600U)
                arm_start_zero_now(axis, now_ms);
            break;
        default:
            break;
        }
        break;


    case ARM_STATE_READY:
        if ((int32_t)(now_ms - g[axis].next_pos_ms) >= 0)
        {
            g[axis].next_pos_ms = now_ms + ARM_POSITION_POLL_MS;
            (void)motor_bus_x42s_request_position(addr);
            if (arm_cache_position(addr, &pos, 400U) != 0U)
            {
                g[axis].pos_tenths = pos;
                g[axis].pos_mm = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
            }
        }
        break;

    case ARM_STATE_MOVING:
        if (g[axis].move_issued == 0U)
        {
            if (arm_issue_move(axis) != 0U)
            {
                g[axis].move_issued = 1U;
                g[axis].deadline_ms = now_ms + ARM_MOVE_TIMEOUT_MS;
                motor_bus_x42s_invalidate_status(addr);
                motor_bus_x42s_invalidate_position(addr);
                g[axis].next_arrive_ms = now_ms + 30U;
            }
            else
            {
                g[axis].fault = ARM_FAULT_MOTOR;
                g[axis].state = ARM_STATE_FAULT;
            }
        }
        else if ((int32_t)(now_ms - g[axis].next_arrive_ms) >= 0)
        {
            g[axis].next_arrive_ms = now_ms + ARM_ARRIVE_POLL_MS;
            (void)motor_bus_x42s_request_status(addr);
            (void)motor_bus_x42s_request_position(addr);
            if (arm_cache_status(addr, &mf, 300U) != 0U && (mf & 0x02U) != 0U)
            {
                if (arm_cache_position(addr, &pos, 400U) != 0U)
                {
                    float mm = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
                    float diff = mm - g[axis].target_mm;
                    if (diff < 0.0f)
                        diff = -diff;
                    if (diff <= ARM_ARRIVE_TOL_MM)
                    {
                        g[axis].pos_tenths = pos;
                        g[axis].pos_mm = mm;
                        g[axis].move_issued = 0U;
                        g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                        g[axis].flags |= ARM_FLAG_ARRIVED;
                        g[axis].next_pos_ms = now_ms;
                        g[axis].state = ARM_STATE_READY;
                        break;
                    }
                }
            }
            if ((int32_t)(now_ms - g[axis].deadline_ms) >= 0)
            {
                arm_issue_stop(axis);
                g[axis].move_issued = 0U;
                g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[axis].fault = ARM_FAULT_TIMEOUT;
                g[axis].state = ARM_STATE_FAULT;
            }
        }
        break;

    case ARM_STATE_TRAVEL:
        if (g[axis].travel_started == 0U)
        {
            float v = (g[axis].move_speed_mm_s > 0.0f) ? g[axis].move_speed_mm_s
                                                       : g_cfg[axis].speed_mm_s * 0.5f;
            /* 朝与回零相反的方向走（即另一端限位方向） */
            arm_jog_mm_s(axis, -(float)g[axis].home_dir * v);
            g[axis].travel_deadline_ms = now_ms + 40000U;
            g[axis].travel_started = 1U;
        }
        else
        {
            if ((int32_t)(now_ms - g[axis].next_pos_ms) >= 0)
            {
                g[axis].next_pos_ms = now_ms + 100U;
                (void)motor_bus_x42s_request_position(addr);
                if (arm_cache_position(addr, &pos, 300U) != 0U)
                {
                    g[axis].pos_tenths = pos;
                    g[axis].pos_mm = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
                }
            }
            /* 碰到另一端限位：停车回就绪，不报故障（校准用） */
            if (arm_limit_active(axis) != 0U)
            {
                arm_issue_stop(axis);
                g[axis].travel_started = 0U;
                g[axis].target_mm = g[axis].pos_mm;
                g[axis].next_pos_ms = now_ms;
                g[axis].state = ARM_STATE_READY;
            }
            else if ((int32_t)(now_ms - g[axis].travel_deadline_ms) >= 0)
            {
                arm_issue_stop(axis);
                g[axis].travel_started = 0U;
                g[axis].fault = ARM_FAULT_TIMEOUT;
                g[axis].state = ARM_STATE_FAULT;
            }
        }
        break;

    case ARM_STATE_JOG:
        if (g[axis].jog_started == 0U)
        {
            int32_t delta = g[axis].jog_delta;
            if (delta == 0)
            {
                g[axis].state = ARM_STATE_READY;
                break;
            }
            /* 点动也要按该轴方向系数换算（与绝对定位一致） */
            arm_jog_mm_s(axis, ((delta > 0) ? 1.0f : -1.0f) * ARM_JOG_SPEED_MM_S *
                             (float)g_cfg[axis].dir_sign);
            g[axis].jog_until_ms = now_ms +
                (uint32_t)(((float)((delta > 0) ? delta : -delta)) /
                           (ARM_JOG_SPEED_MM_S * 100.0f) * 1000.0f);
            g[axis].jog_started = 1U;
        }
        else if ((int32_t)(now_ms - g[axis].jog_until_ms) >= 0)
        {
            arm_issue_stop(axis);
            g[axis].jog_started = 0U;
            g[axis].jog_delta = 0;
            g[axis].next_pos_ms = now_ms;
            g[axis].state = (g[axis].homed != 0U) ? ARM_STATE_READY : ARM_STATE_READY;
        }
        break;

    case ARM_STATE_FAULT:
        if ((int32_t)(now_ms - g[axis].next_pos_ms) >= 0)
        {
            g[axis].next_pos_ms = now_ms + ARM_POSITION_POLL_MS;
            (void)motor_bus_x42s_request_position(addr);
            if (arm_cache_position(addr, &pos, 400U) != 0U)
            {
                g[axis].pos_tenths = pos;
                g[axis].pos_mm = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
            }
        }
        break;

    default:
        break;
    }
}

/* ---------------- 命令执行 ---------------- */

static void arm_execute(uint8_t op, uint8_t axis, int32_t target_0p01mm)
{
    float mm;

    if (axis >= ARM_AXIS_COUNT)
        return;

    switch (op)
    {
    case ARM_CMD_HOME:
        /* 先解除驱动器堵转/过热保护，否则限位处起步会推不动 */
        (void)motor_bus_x42s_clear_protection(g_cfg[axis].addr);
        /* 重新初始化（含解除堵转保护）后再回零 */
        g[axis].fault = ARM_FAULT_NONE;
        g[axis].homed = 0U;
        g[axis].want_home = 1U;
        g[axis].home_start_pressed = arm_switch_active(axis); /* 按下 HOME 这一刻的开关状态 */
        g[axis].home_start_lim = arm_limit_active(axis);
        g[axis].init_stage = 0U;
        g[axis].flags &= (uint8_t)~(ARM_FLAG_HOMED | ARM_FLAG_ARRIVED | ARM_FLAG_MOVING);
        g[axis].state = ARM_STATE_INIT;
        break;

    case ARM_CMD_MOVE_ABS:
        if (g[axis].state != ARM_STATE_READY || g[axis].homed == 0U)
            break;
        mm = (float)target_0p01mm / 100.0f;
        if (mm < g_cfg[axis].min_mm)
            mm = g_cfg[axis].min_mm;
        if (mm > g_max_mm[axis])
            mm = g_max_mm[axis];
        g[axis].target_mm = mm;
        g[axis].move_speed_mm_s = (g[axis].req_speed_0p1 > 0)
                                     ? (float)g[axis].req_speed_0p1 / 10.0f
                                     : g_cfg[axis].speed_mm_s;
        g[axis].move_accel_mm_s2 = (g[axis].req_accel_mm_s2 > 0U)
                                       ? (float)g[axis].req_accel_mm_s2
                                       : g_cfg[axis].accel_mm_s2;
        g[axis].move_issued = 0U;
        g[axis].flags &= (uint8_t)~ARM_FLAG_ARRIVED;
        g[axis].flags |= ARM_FLAG_MOVING;
        g[axis].state = ARM_STATE_MOVING;
        break;

    case ARM_CMD_STOP:
        arm_issue_stop(axis);
        g[axis].move_issued = 0U;
        g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
        g[axis].state = (g[axis].homed != 0U) ? ARM_STATE_READY : ARM_STATE_INIT;
        g[axis].init_stage = 0U;
        break;

    case ARM_CMD_CLEAR_FAULT:
        g[axis].fault = ARM_FAULT_NONE;
        g[axis].want_home = 0U;
        g[axis].init_stage = 0U;
        g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
        g[axis].state = ARM_STATE_INIT;
        break;

    case ARM_CMD_TRAVEL_TEST:
        /* 行程校准：要求已回零，朝另一端限位慢速走，碰到自动停回就绪 */
        if (g[axis].state != ARM_STATE_READY || g[axis].homed == 0U)
            break;
        g[axis].move_speed_mm_s = (g[axis].req_speed_0p1 > 0)
                                     ? (float)g[axis].req_speed_0p1 / 10.0f
                                     : g_cfg[axis].speed_mm_s * 0.5f;
        g[axis].travel_started = 0U;
        g[axis].flags &= (uint8_t)~ARM_FLAG_ARRIVED;
        g[axis].state = ARM_STATE_TRAVEL;
        break;

    case ARM_CMD_SET_MM_PER_REV:
    {
        /* target 字段单位为 0.01 mm/rev，范围 5.00 ~ 500.00 mm/rev */
        if (target_0p01mm >= 500 && target_0p01mm <= 50000)
        {
            g_mpr[axis] = (float)target_0p01mm / 100.0f;
        }
        break;
    }

    case ARM_CMD_SET_MAX_MM:
    {
        /* target 单位 0.01mm，范围 1.00 ~ 500.00mm */
        if (target_0p01mm >= 100 && target_0p01mm <= 50000)
        {
            g_max_mm[axis] = (float)target_0p01mm / 100.0f;
            if (g[axis].target_mm > g_max_mm[axis])
                g[axis].target_mm = g_max_mm[axis];
        }
        break;
    }

    case ARM_CMD_CLEAR_PROTECT:
        /* 只解除驱动器锁存的堵转/过热/过流保护 */
        (void)motor_bus_x42s_clear_protection(g_cfg[axis].addr);
        break;

    case ARM_CMD_JOG:
        if (g[axis].homed == 0U || g[axis].state != ARM_STATE_READY)
        {
            g[axis].last_reject = (g[axis].homed == 0U) ? 1U : 2U;
            break;
        }
    {
        int32_t lim = (int32_t)(ARM_JOG_MAX_MM * 100.0f);
        int32_t delta = target_0p01mm;
        if (delta > lim)
            delta = lim;
        if (delta < -lim)
            delta = -lim;
        g[axis].jog_delta = delta;
        g[axis].jog_started = 0U;
        g[axis].flags &= (uint8_t)~ARM_FLAG_ARRIVED;
        g[axis].state = ARM_STATE_JOG;
        break;
    }

    case ARM_CMD_SET_ZERO:
        /* 手动把当前位置设为零（不做找开关运动） */
        g[axis].fault = ARM_FAULT_NONE;
        g[axis].flags &= (uint8_t)~(ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
        g[axis].move_issued = 0U;
        arm_issue_stop(axis);
        arm_request_zero(axis);
        g[axis].zero_pending = 1U;
        g[axis].last_clear_ms = HAL_GetTick();
        g[axis].zero_deadline_ms = HAL_GetTick() + ARM_ZERO_WAIT_MS;
        g[axis].state = ARM_STATE_HOMING;
        g[axis].homing_stage = 4U;
        g[axis].stage_started = 0U;
        break;

    default:
        break;
    }
}

/* ---------------- 对外接口 ---------------- */

/* 原点开关外部中断回调：只记录边沿和当前电平，不做业务判断 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint8_t i;

    for (i = 0U; i < ARM_AXIS_COUNT; ++i)
    {
        if (g_cfg[i].sw_enabled != 0U && GPIO_Pin == g_cfg[i].sw_pin)
        {
            g[i].sw_isr_level =
                (HAL_GPIO_ReadPin(g_cfg[i].sw_port, g_cfg[i].sw_pin) == GPIO_PIN_SET)
                    ? 1U : 0U;
            g[i].sw_isr_edges++;
        }
        if (g_cfg[i].lim_enabled != 0U && GPIO_Pin == g_cfg[i].lim_pin)
        {
            g[i].lim_edges++;
        }
    }

    /* 反向限位：中断里只置标志，armTask 下一周期立即停车（不等消抖） */
    for (i = 0U; i < ARM_AXIS_COUNT; ++i)
    {
        if (g_cfg[i].lim_enabled != 0U && GPIO_Pin == g_cfg[i].lim_pin)
            g[i].lim_isr_pending = 1U;
    }
}

/* 回零触发判定：
 * 1) 消抖后的稳定有效电平；或
 * 2) 本阶段开始后捕获到过边沿，且此刻原始电平确实有效（过滤噪声尖峰）。
 * 高速通过开关时靠 (2) 也不会漏。 */
static uint8_t arm_switch_trigger(uint8_t axis)
{
    if (arm_switch_active(axis) != 0U)
        return 1U;
    if (g[axis].sw_isr_edges != g[axis].stage_edges &&
        arm_switch_raw(axis) != 0U)
        return 1U;
    return 0U;
}

uint8_t arm_init(void)
{
    {
        uint8_t k;
        for (k = 0U; k < ARM_AXIS_COUNT; ++k)
            g_mpr[k] = g_cfg[k].mm_per_rev;
        for (k = 0U; k < ARM_AXIS_COUNT; ++k)
            g_max_mm[k] = g_cfg[k].max_mm;
    }
    uint8_t i;

    {
        uint8_t k;
        for (k = 0U; k < ARM_AXIS_COUNT; ++k)
        {
            if (arm_cmd_q[k] == NULL)
                arm_cmd_q[k] = osMessageQueueNew(ARM_CMD_QUEUE_DEPTH, sizeof(arm_cmd_item_t), NULL);
            if (arm_multi_q == NULL)
                arm_multi_q = osMessageQueueNew(2U, sizeof(arm_multi_cmd_t), NULL);
        }
    }
    if (arm_multi_q == NULL) return 0U;
    for (i = 0U; i < ARM_AXIS_COUNT; ++i) {
        if (arm_cmd_q[i] == NULL) return 0U;
    }
    memset(g, 0, sizeof(g));
    for (i = 0U; i < ARM_AXIS_COUNT; ++i)
    {
        g[i].state = ARM_STATE_INIT;
        g[i].init_stage = 0U;
        /* 原点/限位开关 GPIO：Z 轴 PA12 下端原点、PC5 上端限位（均重配为数字输入） */
        if (g_cfg[i].sw_enabled != 0U)
        {
            GPIO_InitTypeDef init = {0};
            __HAL_RCC_GPIOA_CLK_ENABLE();
            __HAL_RCC_GPIOB_CLK_ENABLE();
            __HAL_RCC_GPIOC_CLK_ENABLE();
            init.Pin = g_cfg[i].sw_pin;
            init.Mode = GPIO_MODE_IT_RISING_FALLING;
            init.Pull = (g_cfg[i].sw_active_high != 0U) ? GPIO_PULLDOWN : GPIO_PULLUP;
            init.Speed = GPIO_SPEED_FREQ_LOW;
            HAL_GPIO_Init(g_cfg[i].sw_port, &init);
            HAL_NVIC_SetPriority(EXTI15_10_IRQn, 7U, 0U);
            HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
        }
        if (g_cfg[i].lim_enabled != 0U)
        {
            GPIO_InitTypeDef lim_init = {0};
            __HAL_RCC_GPIOA_CLK_ENABLE();
            __HAL_RCC_GPIOB_CLK_ENABLE();
            __HAL_RCC_GPIOC_CLK_ENABLE();
            lim_init.Pin = g_cfg[i].lim_pin;
            lim_init.Mode = GPIO_MODE_IT_RISING_FALLING;
            lim_init.Pull = (g_cfg[i].lim_active_high != 0U) ? GPIO_PULLDOWN : GPIO_PULLUP;
            lim_init.Speed = GPIO_SPEED_FREQ_LOW;
            HAL_GPIO_Init(g_cfg[i].lim_port, &lim_init);
            {
                /* 按引脚号选择 EXTI 线路：0..4 -> EXTI0..4，5..9 -> EXTI9_5，10..15 -> EXTI15_10 */
                uint16_t pin = g_cfg[i].lim_pin;
                uint32_t n = 0U;
                IRQn_Type irq;
                while (n < 16U && ((pin >> n) & 1U) == 0U)
                    n++;
                if (n >= 10U)
                    irq = EXTI15_10_IRQn;
                else if (n >= 5U)
                    irq = EXTI9_5_IRQn;
                else
                    irq = (IRQn_Type)(EXTI0_IRQn + (int32_t)n);
                HAL_NVIC_SetPriority(irq, 7U, 0U);
                HAL_NVIC_EnableIRQ(irq);
            }
            g[i].lim_stable = arm_limit_raw(i);
        }
    }
    return 1U;
}

uint8_t arm_is_busy(void)
{
    uint8_t i;
    for (i = 0U; i < ARM_AXIS_COUNT; ++i)
    {
        if (g[i].state == ARM_STATE_HOMING || g[i].state == ARM_STATE_MOVING ||
            g[i].state == ARM_STATE_JOG || g[i].state == ARM_STATE_TRAVEL)
            return 1U;
    }
    return 0U;
}

uint8_t arm_get_cmd_queue_count(uint8_t axis)
{
    if (axis >= ARM_AXIS_COUNT || arm_cmd_q[axis] == NULL)
        return 0U;
    return (uint8_t)osMessageQueueGetCount(arm_cmd_q[axis]);
}

uint8_t arm_get_status(uint8_t axis, arm_status_t *status)
{
    if (status == NULL || axis >= ARM_AXIS_COUNT)
        return 0U;
    status->state = g[axis].state;
    status->fault = g[axis].fault;
    status->flags = g[axis].flags;
    status->axis = axis;
    status->addr = g_cfg[axis].addr;
    status->position_mm = g[axis].pos_mm;
    status->target_mm = g[axis].target_mm;
    status->position_tenths = g[axis].pos_tenths;
    status->sw_home_enabled = g_cfg[axis].sw_enabled;
    status->lim_enabled = g_cfg[axis].lim_enabled;
    status->lim_raw = (g_cfg[axis].lim_enabled != 0U) ? arm_limit_raw(axis) : 0U;
    status->move_speed_mm_s = g[axis].move_speed_mm_s;
    status->move_accel_mm_s2 = g[axis].move_accel_mm_s2;
    status->mm_per_rev = g_mpr[axis];
    status->max_mm = g_max_mm[axis];
    return 1U;
}

void arm_command_multi(const arm_multi_cmd_t *cmd)
{
    if (cmd == NULL || cmd->count == 0U || cmd->count > ARM_MULTI_MAX_AXES)
        return;
    if (arm_multi_q == NULL)
        return;
    /* 非阻塞投递：队列满时由调用者看到 last_reject=3，不覆盖已有命令 */
    (void)osMessageQueuePut(arm_multi_q, cmd, 0U, 0U);
}

void arm_command(uint8_t op, uint8_t axis, int32_t target_0p01mm,
                 uint16_t speed_0p1mm_s, uint16_t accel_mm_s2)
{
    arm_cmd_item_t item;

    if (axis >= ARM_AXIS_COUNT)
        return;
    if (arm_cmd_q[axis] == NULL)
        return;
    item.op = op;
    item.target_0p01mm = target_0p01mm;
    item.speed_0p1mm_s = (int16_t)speed_0p1mm_s;
    item.accel_mm_s2 = accel_mm_s2;
    /* 非阻塞投递：队列满时计数丢弃，不在这里阻塞调用者 */
    if (osMessageQueuePut(arm_cmd_q[axis], &item, 0U, 0U) != osOK)
        arm_cmd_dropped++;
}

void arm_poll(uint32_t now_ms)
{
    uint8_t i;
    if (safety_is_estop() != 0U)
    {
        uint8_t k;
        for (k = 0U; k < ARM_AXIS_COUNT; ++k)
        {
            if (g[k].state == ARM_STATE_MOVING || g[k].state == ARM_STATE_HOMING ||
                g[k].state == ARM_STATE_JOG || g[k].state == ARM_STATE_TRAVEL)
            {
                arm_issue_stop(k);
                g[k].move_issued = 0U;
                g[k].jog_started = 0U;
                g[k].zero_pending = 0U;
                g[k].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[k].fault = ARM_FAULT_ABORTED;
                g[k].state = ARM_STATE_FAULT;
            }
        }
    }

    if (arm_multi_q != NULL)
    {
        arm_multi_cmd_t multi;
        if (osMessageQueueGet(arm_multi_q, &multi, NULL, 0U) == osOK)
            arm_run_multi(&multi);
    }


    for (i = 0U; i < ARM_AXIS_COUNT; ++i)
    {
        /* 先取队列里的下一条命令（每周期最多一条，保证顺序） */
        if (arm_cmd_q[i] != NULL)
        {
            arm_cmd_item_t item;
            if (osMessageQueueGet(arm_cmd_q[i], &item, NULL, 0U) == osOK)
            {
                g[i].pending = 1U;
                g[i].pending_op = item.op;
                g[i].pending_target = item.target_0p01mm;
                g[i].req_speed_0p1 = item.speed_0p1mm_s != 0 ? item.speed_0p1mm_s : g[i].req_speed_0p1;
                g[i].req_accel_mm_s2 = item.accel_mm_s2 != 0U ? item.accel_mm_s2 : g[i].req_accel_mm_s2;
            }
        }
        if (g[i].pending != 0U)
        {
            uint8_t op = g[i].pending_op;
            int32_t target = g[i].pending_target;
            g[i].pending = 0U;
            arm_execute(op, i, target);
        }
        arm_poll_axis(i, now_ms);
    }
}

/* ── 独立机械臂任务（10ms，状态机+回零算法）────────────────────────── */
void arm_task(void *argument)
{
    uint32_t next = osKernelGetTickCount();
    (void)argument;
    for (;;)
    {
        safety_beat(SAFETY_BEAT_ARM);
        arm_poll(HAL_GetTick());
        system_wait_period(&next, 10U);
    }
}


