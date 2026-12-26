/* R1 arm. Z (5) uses F429 feedback homing; X (6) uses native homing.
 * R uses the original soft reference. No automatic homing at boot.
 * 位置换算：驱动器单位 0.1°，每电机转一圈 = mm_per_rev 毫米（待标定）。
 *
 * 安全策略：
 *   1) 上电不自动回零：初始化完成只到 READY(未回零)，必须收到 HOME 命令才运动；
 *   2) MOVE_ABS 要求该轴已回零（homed=1），否则忽略；
 *   3) 离线轴每 2s 自动重试初始化，电机上电后自动恢复。
 *
 * Z HOME: see z_poll(). Manual SET_ZERO remains a bottom reference.
 *
 * 所有总线读写都走 X42S 的异步缓存：本文件不阻塞、不直接操作 USART3。
 */

#include "arm/arm_control.h"
#include "arm/arm_scurve.h"
#include "arm_shaper.h"
#include "config/config_app.h"
#include "safety/safety_monitor.h"
#include "cmsis_os.h"
#include "motor_bus/motor_bus_x42s.h"
#include "motor_bus/motor_bus_chassis.h"
#include "main.h"
#include "system/system_timing.h"

#include <math.h>
#include <string.h>

/* 前向声明（开关相关函数在文件后部定义，回零状态机先用到） */
static uint8_t arm_switch_raw(uint8_t axis);
static uint8_t arm_switch_active(uint8_t axis);
static uint8_t arm_switch_trigger(uint8_t axis);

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
#define ARM_VEL_WATCHDOG_MS      250U
#define ARM_VEL_TX_PERIOD_MS     30U
#define ARM_VEL_POS_POLL_MS      40U
#define ARM_VEL_SOFT_MARGIN      2.0f
#define ARM_VEL_STOP_EPS         0.25f

static float arm_vel_max_speed(uint8_t axis)
{
    if (axis == ARM_AXIS_Z) return 30.0f;
    if (axis == ARM_AXIS_X) return 110.0f;
    if (axis == ARM_AXIS_R) return 110.0f;
    return 30.0f;
}

static float arm_vel_default_accel(uint8_t axis)
{
    if (axis == ARM_AXIS_Z) return 100.0f;
    if (axis == ARM_AXIS_X) return 500.0f;
    if (axis == ARM_AXIS_R) return 280.0f;
    return 100.0f;
}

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
    uint8_t home_mode;
    uint16_t home_col_rpm;
    uint32_t home_col_timeout_ms;
    uint16_t home_col_sl_rpm;
    uint16_t home_col_sl_ma;
    uint16_t home_col_sl_ms;
} arm_axis_cfg_t;

static float g_mpr[ARM_AXIS_COUNT];
/* Volatile calibration. RK restores the saved value on connection. */
static float g_r_safe_z_mm = ARM_R_SAFE_Z_MIN_MM;
static float g_max_mm[ARM_AXIS_COUNT]; /* 运行时软上限（默认取配置，可被 0x05 op=13 覆盖） */

static const arm_axis_cfg_t g_cfg[ARM_AXIS_COUNT] =
{
    { /* Z lift; native collision parameters unused */
      ARM_Z_MOTOR_ADDR, (int8_t)ARM_Z_DIR_SIGN, ARM_Z_MM_PER_REV,
      ARM_Z_MIN_MM, ARM_Z_MAX_MM, ARM_Z_SPEED_MM_S, ARM_Z_ACCEL_MM_S2,
      (uint8_t)ARM_Z_HOME_SWITCH_ENABLE, ARM_Z_HOME_PORT, ARM_Z_HOME_PIN,
      (uint8_t)ARM_Z_HOME_ACTIVE_HIGH, (int8_t)ARM_Z_HOMING_DIR_SIGN,
      ARM_Z_HOMING_SPEED_MM_S, ARM_Z_HOMING_SLOW_MM_S, ARM_Z_HOME_BACKOFF_MM,
      ARM_Z_HOMING_MAX_MM, ARM_Z_ZERO_OFFSET_MM,
      (uint8_t)ARM_Z_LIMIT_SWITCH_ENABLE, ARM_Z_LIMIT_PORT, ARM_Z_LIMIT_PIN,
      (uint8_t)ARM_Z_LIMIT_ACTIVE_HIGH,
      (uint8_t)ARM_Z_HOME_MODE, 0U, 0U, 0U, 0U, 0U },
    { /* axis1：X 伸缩轴，电机 6（无限位碰撞回零） */
      ARM_X_MOTOR_ADDR, (int8_t)ARM_X_DIR_SIGN, ARM_X_MM_PER_REV,
      ARM_X_MIN_MM, ARM_X_MAX_MM, ARM_X_SPEED_MM_S, ARM_X_ACCEL_MM_S2,
      (uint8_t)ARM_X_HOME_SWITCH_ENABLE, ARM_X_HOME_PORT, ARM_X_HOME_PIN,
      (uint8_t)ARM_X_HOME_ACTIVE_HIGH, (int8_t)ARM_X_HOMING_DIR_SIGN,
      ARM_X_HOMING_SPEED_MM_S, ARM_X_HOMING_SLOW_MM_S, ARM_X_HOME_BACKOFF_MM,
      ARM_X_HOMING_MAX_MM, ARM_X_ZERO_OFFSET_MM,
      (uint8_t)ARM_X_LIMIT_SWITCH_ENABLE, ARM_X_LIMIT_PORT, ARM_X_LIMIT_PIN,
      (uint8_t)ARM_X_LIMIT_ACTIVE_HIGH,
      (uint8_t)ARM_X_HOME_MODE, ARM_X_HOME_COLLISION_RPM,
      ARM_X_HOME_COLLISION_TIMEOUT_MS, ARM_X_HOME_COLLISION_SL_RPM,
      ARM_X_HOME_COLLISION_SL_MA, ARM_X_HOME_COLLISION_SL_MS },
    { /* axis2：R 旋转底座，电机 7（1:3 同步带 120°/rev，软原点回零 + ±180° 软限位） */
      ARM_R_MOTOR_ADDR, (int8_t)ARM_R_DIR_SIGN, ARM_R_DEG_PER_REV,
      ARM_R_MIN_DEG, ARM_R_MAX_DEG, ARM_R_SPEED_DEG_S, ARM_R_ACCEL_DEG_S2,
      (uint8_t)ARM_R_HOME_SWITCH_ENABLE, NULL, 0U,
      0U, (int8_t)ARM_R_HOMING_DIR_SIGN,
      ARM_R_HOMING_SPEED_DEG_S, ARM_R_HOMING_SLOW_DEG_S, ARM_R_HOME_BACKOFF_DEG,
      ARM_R_HOMING_MAX_DEG, ARM_R_ZERO_OFFSET_DEG,
      (uint8_t)ARM_R_LIMIT_SWITCH_ENABLE, NULL, 0U,
      0U,
      (uint8_t)ARM_R_HOME_MODE, 0U, 0U, 0U, 0U, 0U }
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
    uint8_t zero_as_max;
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
    uint8_t travel_stage;
    uint32_t travel_deadline_ms;
    float travel_peak_mm;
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
    uint8_t profile_fault_detail, profile_fault_mf;
    uint8_t last_reject;           /* 最近一次命令拒绝原因 */
    uint8_t col_seen_busy;         /* 碰撞回零是否已观测到进行中标志 */
    uint32_t col_poll_ms;          /* 碰撞回零状态查询节拍 */
    volatile uint8_t lim_isr_pending; /* EXTI 检测到反向限位：立即停车 */
    float vel_target_mm_s;
    float vel_applied_mm_s;
    float vel_accel_mm_s2;
    uint32_t vel_expire_ms;
    uint32_t vel_tx_ms;
    int16_t vel_last_rpm_x10;
} arm_axis_rt_t;

static arm_axis_rt_t g[ARM_AXIS_COUNT];
static volatile uint8_t last_profile_fault;

uint8_t arm_last_profile_fault(void)
{
    return last_profile_fault;
}

static void profile_clear_detail(uint8_t axis)
{
    g[axis].profile_fault_detail = 0U;
    g[axis].profile_fault_mf = 0U;
}

/* ---------------- 开关 / 总线读取 ---------------- */

/* 原始电平（未消抖） */
static uint8_t arm_switch_raw(uint8_t axis)
{
    GPIO_PinState s;

    if (g_cfg[axis].sw_enabled == 0U || g_cfg[axis].sw_port == NULL)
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

    if (g_cfg[axis].lim_enabled == 0U || g_cfg[axis].lim_port == NULL)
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

static uint8_t arm_cache_homing_status(uint8_t addr, uint8_t *flags, uint32_t max_age_ms)
{
    uint32_t age = 0U;

    if (motor_bus_x42s_get_homing_status(addr, flags, &age) == 0U)
    {
        (void)motor_bus_x42s_request_homing_status(addr);
        return 0U;
    }
    if (age > max_age_ms)
    {
        (void)motor_bus_x42s_request_homing_status(addr);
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


/* ── 命令队列（每个轴一条）：链路任务/上位机投递，armTask 消费，保证命令不覆盖 ── */
typedef struct
{
    uint8_t op;
    uint16_t r_epoch;
    int32_t target_0p01mm;
    int16_t speed_0p1mm_s;
    uint16_t accel_mm_s2;
} arm_cmd_item_t;

typedef struct {
    arm_multi_cmd_t cmd;
    uint16_t r_epoch;
} arm_multi_item_t;
static volatile uint16_t r_epoch;
static volatile uint8_t r_stop_pending;

#define ARM_CMD_QUEUE_DEPTH 8U
static osMessageQueueId_t arm_cmd_q[ARM_AXIS_COUNT];
static volatile uint32_t arm_cmd_dropped;
static osMessageQueueId_t arm_multi_q;  /* 多轴命令队列：链路任务投递，armTask 消费 */

/* Both configuration fields are in hundredths of a mm. Compare the
 * signed encoder displacement by cross-multiplication. A rounded mm
 * reading can otherwise round a sub-threshold count UP to the floor,
 * or round a count that is exactly on the floor DOWN. */
static uint8_t z_encoder_at_rotation_height(int32_t ticks)
{
    const int64_t z = (int64_t)ticks - g[ARM_AXIS_Z].zero_raw;
    if (z < INT32_MIN || z > INT32_MAX) return 0U;
    const int32_t pitch_cmm = (int32_t)roundf(g_mpr[ARM_AXIS_Z] * 100.f);
    const int32_t floor_cmm = (int32_t)roundf(g_r_safe_z_mm * 100.f);
    return pitch_cmm > 0 && z * g_cfg[ARM_AXIS_Z].dir_sign * pitch_cmm >=
                            (int64_t)floor_cmm * (int32_t)ARM_TENTHS_PER_REV;
}

/* Never borrow the FD arrival or linear travel tolerances. The cached
 * count must pass independently. Accept a lower floating display only
 * when it exactly reproduces that same, already verified encoder count. */
static uint8_t arm_z_safe_for_rotate(void)
{
    const arm_axis_rt_t *z = &g[ARM_AXIS_Z];
    if (!z->homed || !(z->target_mm >= g_r_safe_z_mm) ||
        !z_encoder_at_rotation_height(z->pos_tenths)) return 0U;
    return z->pos_mm >= g_r_safe_z_mm ||
           z->pos_mm == arm_tenths_to_mm(ARM_AXIS_Z,z->pos_tenths - z->zero_raw);
}

static uint8_t arm_can_start_r(void)
{
    int32_t ticks;
    uint32_t age;
    if (!arm_z_safe_for_rotate()) return 0U;
    /* Reject a new low reading even before the READY cache refresh.
     * An absent/stale sample cannot drive the motor: profile_move()
     * waits for one, manual_r_height_ok() aborts before transmission. */
    if (motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR, &ticks, &age) && age <= 400U)
        return z_encoder_at_rotation_height(ticks);
    return 1U;
}

/* Manual modes do not enter profile_move(). Recheck the latest Z
 * reply before sending a jog or velocity update and while it is active. */
static uint8_t manual_r_height_ok(void)
{
    int32_t ticks;
    uint32_t age;
    if (!arm_z_safe_for_rotate()) return 0U;
    if (!motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR, &ticks, &age) || age > 400U) {
        (void)motor_bus_x42s_request_position(ARM_Z_MOTOR_ADDR);
        return 0U;
    }
    if (age >= 80U && g[ARM_AXIS_Z].state == ARM_STATE_READY)
        (void)motor_bus_x42s_request_position(ARM_Z_MOTOR_ADDR);
    return z_encoder_at_rotation_height(ticks);
}

static uint8_t arm_r_is_rotating(void)
{
    return (g[ARM_AXIS_R].state == ARM_STATE_MOVING ||
            g[ARM_AXIS_R].state == ARM_STATE_JOG ||
            g[ARM_AXIS_R].state == ARM_STATE_VEL) ? 1U : 0U;
}

/* Multi-axis requests use each axis's own MOVING path. */
static void arm_run_multi(const arm_multi_cmd_t *cmd)
{
    uint8_t i;
    uint8_t has_r = 0U;
    uint8_t has_z = 0U;
    float z_target_mm = 0.0f;

    if (cmd == NULL || cmd->count == 0U || cmd->count > ARM_MULTI_MAX_AXES)
        return;
    for (i = 0U; i < cmd->count; ++i)
    {
        uint8_t a = cmd->item[i].axis;
        float mm;
        if (a >= ARM_AXIS_COUNT || g[a].state != ARM_STATE_READY || g[a].homed == 0U)
            return; /* 任一轴未就绪就不动，避免半路动作 */
        mm = (float)cmd->item[i].target_0p01mm / 100.0f;
        if (mm < g_cfg[a].min_mm)
            mm = g_cfg[a].min_mm;
        if (mm > g_max_mm[a])
            mm = g_max_mm[a];
        for (unsigned j=0; j<i; ++j) if (cmd->item[j].axis == a) return;
        if (a == ARM_AXIS_R)
            has_r = 1U;
        if (a == ARM_AXIS_Z)
        {
            has_z = 1U;
            z_target_mm = mm;
        }
    }
    if (safety_is_estop() || r_stop_pending || motor_bus_chassis_moving()) return;
    if (has_r != 0U &&
        (arm_can_start_r() == 0U ||
         (has_z != 0U && z_target_mm < g_r_safe_z_mm)))
    {
        g[ARM_AXIS_R].last_reject = ARM_REJECT_Z_LOW;
        return;
    }
    if (has_z != 0U && z_target_mm < g_r_safe_z_mm && arm_r_is_rotating() != 0U)
    {
        g[ARM_AXIS_Z].last_reject = ARM_REJECT_Z_LOW;
        return;
    }
    for (i = 0U; i < cmd->count; ++i)
    {
        uint8_t a = cmd->item[i].axis;
        float mm = (float)cmd->item[i].target_0p01mm / 100.0f;
        if (mm < g_cfg[a].min_mm)
            mm = g_cfg[a].min_mm;
        if (mm > g_max_mm[a])
            mm = g_max_mm[a];
        g[a].last_reject = ARM_REJECT_NONE;
        profile_clear_detail(a);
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
    /* R keeps the same accepted target while its trajectory runs. */
}

/* Z/X use native FD. R uses F6 for long moves, then a gentle FD lock. */
enum { FD_IDLE, FD_START, FD_ACK, FD_WAIT, R_STREAM };
#define FD_POLL_MS         15U
#define FD_FRESH_MS       120U
#define FD_STALE_MS       800U
#define FD_DWELL_GAP_MS    45U /* a missed sample is not evidence of stillness */
#define FD_DWELL_MS        35U
#define R_DWELL_MS         50U
#define R_QUIET_DEG       .25f
#define PROFILE_LIMIT_TOL 1.5f /* linear feedback only, never a command allowance */

typedef struct {
    uint8_t phase, owned, still, bad_status, mf;
    uint32_t bad_status_ms, arrived_ms, settle_ms;
    uint8_t arrived_seen, has_z;
    uint32_t verified_z_ms;
    int32_t verified_z;
    float goal;
    uint32_t begin_ms, sample_ms, since_ms;
    int32_t low, high;
} arm_profile_t;
static arm_profile_t profiles[ARM_AXIS_COUNT];

/* Only R can own an F6 stream. The planner remains in load degrees.
 * Use signed time differences across the HAL tick rollover. */
#define R_SAMPLE_MS       20U
#define R_LOOKAHEAD_S     (.001f*R_SAMPLE_MS)
#define R_DIRECT_DEG      3.0f
#define R_KP              1.4f
#define R_TRIM_DPS        8.0f
static struct {
    arm_scurve_t curve;
    arm_shaper_t shaper;
    float v_max, a_max, trim, roundoff;
    int16_t previous, slew_left;
    uint32_t epoch, next, rest_ms;
    uint8_t resting, zero_acked, replanning, outside;
} rs;

static void profile_release(uint8_t axis, uint8_t abort_move)
{
    if (axis == ARM_AXIS_R) memset(&rs, 0, sizeof(rs));
    if (profiles[axis].owned) (void)motor_bus_arm_end(g_cfg[axis].addr, abort_move);
    memset(&profiles[axis], 0, sizeof(profiles[axis]));
}

static void arm_issue_stop(uint8_t axis)
{
    {
        uint8_t owned = profiles[axis].owned;
        profile_release(axis, 1U);
        if (owned) return; /* reserved FE also works with a full control FIFO */
    }
    (void)motor_bus_x42s_stop(g_cfg[axis].addr, 0U);
}

static void profile_fault(uint8_t axis, uint8_t code)
{
    arm_axis_rt_t *r = &g[axis];
    ++r_epoch;
    arm_issue_stop(axis);
    r->move_issued = 0U;
    r->flags &= (uint8_t)~(ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
    r->fault = code;
    r->state = ARM_STATE_FAULT;
}

static void profile_motor_fault(uint8_t axis, uint8_t detail)
{
    uint8_t mf = profiles[axis].mf;
    /* A failed begin/ready may precede this move's first feedback pair. */
    if (detail <= ARM_PROFILE_READY_ERR)
        (void)motor_bus_x42s_get_status_flags(g_cfg[axis].addr, &mf, NULL);
    g[axis].profile_fault_detail = detail;
    g[axis].profile_fault_mf = mf;
    last_profile_fault = (uint8_t)((axis << 4U) | (detail & 0x0FU));
    profile_fault(axis, ARM_FAULT_MOTOR);
}

static int32_t profile_goal_ticks(uint8_t axis, float goal)
{
    /* Nearest encoder step, rounded inward at a non-integral soft limit. */
    int32_t n = arm_mm_to_tenths(axis, goal);
    float x = arm_tenths_to_mm(axis, n);
    if (x > g_max_mm[axis]) n -= g_cfg[axis].dir_sign;
    if (x < g_cfg[axis].min_mm) n += g_cfg[axis].dir_sign;
    return n;
}

/* MOVE_ABS only. Both edges of the native FD ramp use the same limit.
 * Never increase a requested acceleration. Keep HOME, FE and jog separate. */
static void linear_ramp(float d, float *v, float *a)
{
    /* Native FD already makes short moves triangular. Do not add a low
     * cruise plateau. Ease only the acceleration, continuously reaching
     * the requested ramp at 20 mm. Leave slow precision requests alone. */
    if (d <= 0.f || d >= 20.f || *v <= 0.f || *a <= 40.f) return;
    const float x = d * .05f;
    const float blend = x*x*(3.f-2.f*x);
    *a = 40.f + (*a-40.f)*(.76f+.24f*blend);
}

static void profile_send(uint8_t axis, uint32_t now_ms, float d)
{
    arm_axis_rt_t *r = &g[axis];
    arm_profile_t *p = &profiles[axis];
    const float pitch = g_mpr[axis];
    const uint8_t trim = axis == ARM_AXIS_R && p->phase == R_STREAM;
    /* Preserve the reserved final 0.6 degree FD at each R limit.
     * The request still wins over both of the trim presets. */
    const uint8_t edge = trim && !rs.replanning && p->goal == r->target_mm &&
                         rs.curve.goal != r->target_mm;
    const float lock_speed = d <= .30f ? 3.0f : 6.0f;
    float v_limit = fminf(r->move_speed_mm_s,axis == ARM_AXIS_Z ? 600.0f :
                         axis == ARM_AXIS_X ? 360.0f : trim ? lock_speed : 18.f);
    float a_limit = fminf(r->move_accel_mm_s2,axis == ARM_AXIS_Z ? 1500.0f :
                         axis == ARM_AXIS_X ? 800.0f : trim ? (edge ? 48.f : 40.f) : 72.f);
    if (axis != ARM_AXIS_R) linear_ramp(d,&v_limit,&a_limit);
    const int64_t raw = (int64_t)r->zero_raw + profile_goal_ticks(axis, r->target_mm);
    if (raw < INT32_MIN || raw > INT32_MAX) {
        profile_fault(axis, ARM_FAULT_LIMIT);
        return;
    }
    /* Quantize down, never silently raise a request to a wire minimum.
     * Zero denotes an invalid speed/ramp for the position mailbox. */
    const float speed = v_limit * 600.0f / pitch;
    const float accel = a_limit * 60.0f / pitch;
    if (!(speed >= 1.f && accel >= 1.f)) {
        profile_motor_fault(axis, ARM_PROFILE_BAD_PARAM);
        return;
    }
    const uint16_t rpm_x10 = (uint16_t)fminf(speed, MOTOR_BUS_X42S_MAX_RPM * 10.0f);
    const uint16_t acc_rpm_s = (uint16_t)fminf(65535.f,accel);
    if (motor_bus_arm_lock(g_cfg[axis].addr, (int32_t)raw, rpm_x10, acc_rpm_s) != HAL_OK) {
        profile_motor_fault(axis, ARM_PROFILE_LOCK_FAIL);
        return;
    }

    /* Use the actual quantized ramp and speed, including the triangular case. */
    const float v = rpm_x10 * pitch / 600.0f;
    const float a = acc_rpm_s * pitch / 60.0f;
    const float seconds = d <= v*v/a ? 2.0f*sqrtf(d/a) : d/v + v/a;
    const uint32_t timeout = (uint32_t)ceilf(2000.0f * seconds + 4000.0f);
    r->deadline_ms = now_ms + (timeout > ARM_MOVE_TIMEOUT_MS ? timeout : ARM_MOVE_TIMEOUT_MS);
    /* A slow X/Z FD can traverse less than the encoder spread in 35 ms.
     * Gate fallback dwell on travel time, as for R. A genuine X/Z bit 1
     * and subsequent in-band position still use the fast path. */
    p->settle_ms = (uint32_t)ceilf(1000.f*seconds);
    p->goal = r->target_mm;
    p->phase = FD_ACK;
    r->move_issued = 1U;
}

/* Select a bounded jerk interval, not an extra wait. Ease short
 * acceleration-limited strokes. A low speed request can collapse
 * the ramp before reaching peak acceleration. */
static float r_jerk_window(float d, float v, float a)
{
    const float ramp = sqrtf(d/a);
    const float short_edge = .11f + fmaxf(0.f,.36f-ramp);
    /* Lower requested accelerations leave time to soften the jerk
     * transitions. Keep the fast 900 deg/s^2 stroke at 110 ms. */
    const float gentle = .11f+.08f*fminf(1.f,(900.f-a)/360.f);
    const float desired = fmaxf(gentle,fmaxf(short_edge,.16f*ramp));
    return fminf(.22f,fmaxf(.08f,fminf(desired,v/a)));
}

static void r_plan(uint32_t now_ms)
{
    arm_axis_rt_t *r = &g[ARM_AXIS_R];
    arm_profile_t *p = &profiles[ARM_AXIS_R];
    const float d = fabsf(r->target_mm-r->pos_mm);
    const float pitch = g_mpr[ARM_AXIS_R];
    memset(&rs, 0, sizeof(rs));
    /* Plan at a realizable wire speed. Clipping a non-integral cruise
     * only when transmitting it would accumulate a distance deficit. */
    const float requested = fminf(r->move_speed_mm_s,450.0f);
    const float wire_cap = fminf(MOTOR_BUS_X42S_MAX_RPM*10.f,floorf(requested*600.f/pitch));
    rs.v_max = wire_cap*pitch/600.f;
    const float requested_accel = fminf(r->move_accel_mm_s2,900.0f);
    rs.a_max = fminf(65535.f,floorf(requested_accel*60.f/pitch))*pitch/60.f;
    if (!(rs.v_max > 0.0f && rs.a_max > 0.0f)) {
        profile_motor_fault(ARM_AXIS_R, ARM_PROFILE_BAD_PARAM);
        return;
    }
    int64_t raw = (int64_t)r->zero_raw + profile_goal_ticks(ARM_AXIS_R, r->target_mm);
    if (raw < INT32_MIN || raw > INT32_MAX) {
        profile_fault(ARM_AXIS_R, ARM_FAULT_LIMIT);
        return;
    }
    const float u = r_jerk_window(d,rs.v_max,rs.a_max);
    /* Leave the last fraction of a degree to closed-loop position mode
     * at a hard travel boundary. The target itself is never relaxed. */
    float stop = r->target_mm;
    if (stop > r->pos_mm) stop = fminf(stop, g_max_mm[ARM_AXIS_R]-.6f);
    else stop = fmaxf(stop, g_cfg[ARM_AXIS_R].min_mm+.6f);
    if (!arm_scurve_plan(&rs.curve, r->pos_mm, stop,
                         rs.v_max, rs.a_max, rs.a_max/u) ||
        !arm_shaper_init(&rs.shaper,&rs.curve)) {
        profile_motor_fault(ARM_AXIS_R, ARM_PROFILE_BAD_PARAM);
        return;
    }
    rs.epoch = rs.next = now_ms;
    p->still = 0U;
    p->goal = r->target_mm;
    p->phase = R_STREAM;
    r->move_issued = 1U;
    uint32_t timeout = (uint32_t)ceilf(2000.f*rs.shaper.total+4000.f);
    r->deadline_ms = now_ms + (timeout > ARM_MOVE_TIMEOUT_MS ? timeout : ARM_MOVE_TIMEOUT_MS);
}

static uint8_t profile_settled(uint8_t axis, int32_t pos, uint32_t sample_ms, float error);

static void profile_complete(uint8_t axis, uint32_t now_ms)
{
    arm_axis_rt_t *r = &g[axis];
    if (motor_bus_arm_end(g_cfg[axis].addr, 0U) != HAL_OK) {
        profile_motor_fault(axis, ARM_PROFILE_END_ERR);
        return;
    }
    if (axis == ARM_AXIS_R) memset(&rs, 0, sizeof(rs));
    memset(&profiles[axis], 0, sizeof(profiles[axis]));
    r->move_issued = 0U;
    r->flags &= (uint8_t)~ARM_FLAG_MOVING;
    r->flags |= ARM_FLAG_ARRIVED;
    r->next_pos_ms = now_ms;
    r->state = ARM_STATE_READY;
}

static void r_stream(uint32_t now_ms, uint32_t sample_ms, uint8_t fresh,
                     uint32_t status_ms, float error)
{
    arm_axis_rt_t *r = &g[ARM_AXIS_R];
    arm_profile_t *p = &profiles[ARM_AXIS_R];
    if (rs.resting) {
        if (!rs.zero_acked) {
            HAL_StatusTypeDef ack = motor_bus_r_confirm_zero();
            if (ack == HAL_ERROR) {
                profile_motor_fault(ARM_AXIS_R,ARM_PROFILE_READY_ERR);
                return;
            }
            if (ack == HAL_BUSY) {
                /* Only reached with a free mailbox after a lost ACK. */
                if ((int32_t)(now_ms-rs.next) >= 0) {
                    const float max_ramp = roundf(rs.a_max*60.f/g_mpr[ARM_AXIS_R]);
                    if (motor_bus_r_feed(0,(uint16_t)fminf(10.f,max_ramp)) == HAL_ERROR)
                        profile_motor_fault(ARM_AXIS_R,ARM_PROFILE_LOCK_FAIL);
                    else rs.next = now_ms+R_SAMPLE_MS;
                }
                return;
            }
            rs.zero_acked = 1U;
            rs.rest_ms = HAL_GetTick();
            p->still = 0U;
            return;
        }
        /* Position and status must both postdate the acknowledged zero.
         * Poll at normal cadence. Never fill the bus with repeated zeros. */
        if (!fresh || (int32_t)(sample_ms-rs.rest_ms) <= 0 ||
            (int32_t)(status_ms-rs.rest_ms) <= 0) {
            p->still = 0U;
            rs.outside = 0U;
            return;
        }
        /* Reject a single quantization excursion at the deadband edge.
         * Re-reading the same cache entry cannot authorize a correction. */
        if (!p->still || p->sample_ms != sample_ms) {
            if (error <= R_QUIET_DEG) rs.outside = 0U;
            else if (rs.outside < 2U) ++rs.outside;
        }
        if (!profile_settled(ARM_AXIS_R,r->pos_tenths,sample_ms,error)) return;
        if (error <= R_QUIET_DEG) {
            profile_complete(ARM_AXIS_R,now_ms);
            return;
        }
        if (rs.outside < 2U) return;
        if ((rs.replanning || r->target_mm != p->goal) && error > R_DIRECT_DEG &&
                   r->move_speed_mm_s >= g_mpr[ARM_AXIS_R]/600.f) {
            r_plan(now_ms);
            if (p->phase != R_STREAM) return;
        } else {
            profile_send(ARM_AXIS_R,now_ms,error);
            return;
        }
    }
    if ((int32_t)(now_ms-rs.next) < 0) return;
    float t = .001f*(float)(now_ms-rs.epoch);
    if ((!fresh || r->target_mm != p->goal) && !rs.replanning) {
        /* Keep the original direction and limits until a continuous stop.
         * Later setpoints replace the destination, never restart the brake. */
        if (t < rs.shaper.total) {
            arm_shaper_brake(&rs.shaper,&rs.curve,t,rs.a_max);
            rs.epoch = now_ms;
            t = 0.f;
        }
        rs.replanning = 1U;
    }

    const float dir = rs.curve.dir;
    const arm_ref_t ref = arm_shaper_at(&rs.shaper,&rs.curve,t+R_LOOKAHEAD_S);
    float correction = 0.f;
    if (fresh && !rs.replanning && (int32_t)(sample_ms-rs.epoch) >= 0) {
        /* Reconstruct the observation half a millisecond before the
         * cached reply timestamp, never compare it to a future setpoint. */
        float at = fmaxf(0.f, .001f*(float)(sample_ms-rs.epoch) - .0005f);
        float delta = arm_shaper_at(&rs.shaper,&rs.curve,at).p-r->pos_mm;
        const float tick = g_mpr[ARM_AXIS_R]/ARM_TENTHS_PER_REV;
        delta = copysignf(fmaxf(0.f,fabsf(delta)-tick),delta);
        correction = fmaxf(-R_TRIM_DPS, fminf(R_TRIM_DPS, R_KP*delta));
    }
    rs.trim += .20f*(correction-rs.trim);
    /* No sign reversal or free-running tail due to a cached trim. */
    const float fade = fminf(1.f,fabsf(ref.v)/8.f);
    float speed = fmaxf(0.f, fminf(rs.v_max, dir*(ref.v+fade*rs.trim)));
    const uint8_t terminal = t+R_LOOKAHEAD_S >= rs.shaper.total;
    if (terminal) speed = 0.f;
    const float pitch = g_mpr[ARM_AXIS_R];
    /* Velocity and the drive ramp are both capped on the wire. */
    float cap = fminf(MOTOR_BUS_X42S_MAX_RPM*10.f, roundf(rs.v_max*600.f/pitch));
    /* Carry at most half a wire count through the main stroke. Discard
     * it near zero and at saturation, never dither the stationary drive. */
    const float demand = speed*600.f/pitch;
    if (demand < 10.f || demand > cap-1.f) rs.roundoff = 0.f;
    int16_t rpm = (int16_t)fminf(cap, floorf(demand+rs.roundoff+.5f));
    const float remainder = rs.roundoff + (demand-(float)rpm);
    uint16_t ramp = (uint16_t)roundf(rs.a_max*60.f/pitch);
    if (dir*g_cfg[ARM_AXIS_R].dir_sign < 0) rpm = (int16_t)-rpm;
    /* Slew from the last setpoint over one 20 ms interval, instead of
     * applying the maximum slope to every small step (0.1 RPM / .02 s). */
    /* A rounded velocity increment can take more than one period at
     * the allowed slew. Carry its signed unfinished part into the next
     * slope calculation only. Never raise the cap or change direction. */
    const int32_t delta_ramp = ((int32_t)rpm-rs.previous)*5 + rs.slew_left;
    uint32_t command = (uint32_t)(delta_ramp < 0 ? -delta_ramp : delta_ramp);
    int16_t left = command > ramp ? (int16_t)fminf(100.f,(float)(command-ramp)) : 0;
    if (command < 10U) command = 10U;
    if (command < ramp) ramp = (uint16_t)command;
    HAL_StatusTypeDef status = motor_bus_r_feed(rpm, ramp);
    if (status == HAL_ERROR) profile_motor_fault(ARM_AXIS_R, ARM_PROFILE_LOCK_FAIL);
    if (status == HAL_OK) {
        rs.previous = rpm;
        rs.slew_left = delta_ramp < 0 ? (int16_t)-left : left;
        rs.roundoff = fminf(.5f,fmaxf(-.5f,remainder));
        rs.next = now_ms + R_SAMPLE_MS;
        rs.resting = terminal;
    }
}

/* Dwell uses the encoder timestamps and peak-to-peak range, never repeated
 * reads of the same cached position or a chain of small drifting steps. */
static uint8_t profile_settled(uint8_t axis, int32_t pos, uint32_t sample_ms, float error)
{
    arm_profile_t *p = &profiles[axis];
    /* Arrival without bit 1 needs both a stable window and a small error. */
    if (p->phase != R_STREAM && error > (axis == ARM_AXIS_R ? R_QUIET_DEG : .40f)) {
        p->still = 0U;
        return 0U;
    }
    if (p->still && sample_ms == p->sample_ms) return 0U;
    if (pos < p->low) p->low = pos;
    if (pos > p->high) p->high = pos;
    if (!p->still || sample_ms - p->sample_ms > FD_DWELL_GAP_MS ||
        (float)((int64_t)p->high - p->low) * g_mpr[axis] > 0.10f * ARM_TENTHS_PER_REV) {
        p->still = 1U;
        p->low = p->high = pos;
        p->since_ms = sample_ms;
    }
    p->sample_ms = sample_ms;
    return sample_ms - p->since_ms >= (axis == ARM_AXIS_R ? R_DWELL_MS : FD_DWELL_MS);
}

static void profile_move(uint8_t axis, uint32_t now_ms)
{
    const uint8_t addr = g_cfg[axis].addr;
    arm_axis_rt_t *r = &g[axis];
    int32_t z_ticks;
    uint32_t z_age;
    uint8_t safe = axis != ARM_AXIS_R || arm_z_safe_for_rotate();
    /* A fresh Z reply may precede the next READY position refresh. */
    if (axis == ARM_AXIS_R) {
        uint8_t have_z = motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR, &z_ticks, &z_age);
        arm_profile_t *rot = &profiles[ARM_AXIS_R];
        if (have_z) {
            rot->verified_z = z_ticks;
            rot->verified_z_ms = now_ms-z_age;
            rot->has_z = 1U;
        } else if (rot->has_z && g[ARM_AXIS_Z].state == ARM_STATE_MOVING &&
                   profiles[ARM_AXIS_Z].phase == FD_WAIT) {
            /* The Z FD ACK explicitly purges its pre-command cache.
             * Bridge that purge only, without refreshing the sample age. */
            z_ticks = rot->verified_z;
            z_age = now_ms-rot->verified_z_ms;
            have_z = 1U;
        }
        if (!have_z || z_age > 400U) {
            (void)motor_bus_x42s_request_position(ARM_Z_MOTOR_ADDR);
            if (profiles[axis].phase == FD_IDLE) {
                profiles[axis].phase = FD_START;
                profiles[axis].begin_ms = now_ms;
                r->deadline_ms = now_ms + ARM_MOVE_TIMEOUT_MS;
            }
            if (!profiles[axis].owned && safe && now_ms-profiles[axis].begin_ms < 400U &&
                !safety_is_estop() && !motor_bus_chassis_moving() && !r_stop_pending) return;
            profile_fault(axis, ARM_FAULT_ABORTED);
            return;
        }
        if (z_age >= 80U && g[ARM_AXIS_Z].state == ARM_STATE_READY)
            (void)motor_bus_x42s_request_position(ARM_Z_MOTOR_ADDR);
        if (!z_encoder_at_rotation_height(z_ticks)) safe = 0U;
    }
    if (!safe || safety_is_estop() || motor_bus_chassis_moving() || (r_stop_pending & (1U<<axis))) {
        if (!safe) r->last_reject = ARM_REJECT_Z_LOW;
        profile_fault(axis, ARM_FAULT_ABORTED);
        return;
    }
    arm_profile_t *p = &profiles[axis];
    if (p->phase == FD_IDLE) {
        p->phase = FD_START;
        p->begin_ms = r->next_arrive_ms = now_ms;
        r->deadline_ms = now_ms + ARM_MOVE_TIMEOUT_MS;
    }
    if ((int32_t)(now_ms-r->deadline_ms) >= 0) {
        profile_fault(axis, ARM_FAULT_TIMEOUT);
        return;
    }
    if (!p->owned) {
        HAL_StatusTypeDef status = motor_bus_arm_begin(addr);
        if (status == HAL_BUSY) return;
        if (status != HAL_OK) { profile_motor_fault(axis, ARM_PROFILE_BEGIN_ERR); return; }
        p->owned = 1U;
        motor_bus_arm_poll_start(addr, FD_POLL_MS, 0U);
        if (r_stop_pending & (1U<<axis)) { profile_fault(axis, ARM_FAULT_ABORTED); return; }
    }
    HAL_StatusTypeDef bus = motor_bus_arm_ready(addr);
    if (bus == HAL_ERROR) { profile_motor_fault(axis, ARM_PROFILE_READY_ERR); return; }
    if (p->phase == FD_ACK) {
        if (bus != HAL_OK) return; /* sole outstanding FD, including retries */
        motor_bus_arm_poll_start(addr, FD_POLL_MS, 1U);
        p->phase = FD_WAIT;
        p->settle_ms += now_ms;
        p->arrived_seen = 0U;
        p->begin_ms = now_ms;
        p->still = 0U;
    }
    uint8_t mf = 0U;
    int32_t pos;
    uint32_t age = 0U, status_age = 0U;
    /* The cache returns age, not timestamp. Keep the tick and that read
     * together so a tick interrupt cannot make one bad frame look like two. */
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint8_t valid = motor_bus_x42s_get_position(addr, &pos, &age);
    uint32_t sample_ms = valid ? HAL_GetTick()-age : 0U;
    uint8_t flags = motor_bus_x42s_get_status_flags(addr, &mf, &status_age);
    uint32_t status_ms = flags ? HAL_GetTick() - status_age : 0U;
    __set_PRIMASK(key);
    if (flags) p->mf = mf;
    if (flags && status_age <= FD_FRESH_MS) {
        if ((mf & 0x09U) == 1U) {
            p->bad_status = 0U;
        } else if (!p->bad_status) {
            p->bad_status = 1U;
            p->bad_status_ms = status_ms;
            p->still = 0U;
            motor_bus_arm_recheck_status(addr);
        } else if (status_ms != p->bad_status_ms) {
            profile_motor_fault(axis, (mf & 0x08U) ? ARM_PROFILE_MF_STALL_PROT : ARM_PROFILE_MF_DISABLED);
            return;
        }
    }
    if (now_ms - p->begin_ms >= FD_STALE_MS) {
        if (!valid || age >= FD_STALE_MS) {
            profile_motor_fault(axis, ARM_PROFILE_POS_STALE);
            return;
        }
        if (!flags || status_age >= FD_STALE_MS) {
            profile_motor_fault(axis, ARM_PROFILE_STATUS_STALE);
            return;
        }
    }
    if (!valid || age > FD_FRESH_MS) {
        if (p->phase == R_STREAM && bus == HAL_OK && (!p->bad_status || !flags || status_age > FD_FRESH_MS))
            r_stream(now_ms,sample_ms,0U,status_ms,0.f);
        return;
    }
    int64_t rel = (int64_t)pos-r->zero_raw;
    if (rel < INT32_MIN || rel > INT32_MAX) { profile_fault(axis, ARM_FAULT_LIMIT); return; }
    r->pos_tenths = pos;
    r->pos_mm = arm_tenths_to_mm(axis, (int32_t)rel);
    const float tol = axis == ARM_AXIS_R ? 0.0f : PROFILE_LIMIT_TOL;
    if (r->pos_mm < g_cfg[axis].min_mm - tol || r->pos_mm > g_max_mm[axis] + tol ||
        r->target_mm < g_cfg[axis].min_mm || r->target_mm > g_max_mm[axis]) {
        profile_fault(axis, ARM_FAULT_LIMIT);
        return;
    }
    if (bus != HAL_OK) return;
    /* Subtract in encoder units before converting back. For example,
     * float(90.30) - 90 can exceed the inclusive 0.30 degree boundary.
     * Preserve non-centesimal targets clamped to a measured travel limit. */
    const int32_t pitch_c = (int32_t)roundf(g_mpr[axis] * 100.0f);
    const int32_t goal_c = (int32_t)roundf(r->target_mm * 100.0f);
    const int64_t delta = rel * g_cfg[axis].dir_sign * pitch_c - (int64_t)goal_c * 3600;
    const float error = r->target_mm == goal_c / 100.0f
                      ? fabsf((float)delta) / (100.0f * ARM_TENTHS_PER_REV)
                      : fabsf(r->pos_mm - r->target_mm);
    if (p->phase == R_STREAM) {
        if (!p->bad_status || !flags || status_age > FD_FRESH_MS)
            r_stream(now_ms,sample_ms,flags && status_age <= FD_FRESH_MS,status_ms,error);
        return;
    }
    if (!flags || status_age > FD_FRESH_MS || p->bad_status) return;
    /* Explicit short moves from READY retain native position mode. */
    if (p->phase == FD_START ? (axis == ARM_AXIS_R || error > .25f) : r->target_mm != p->goal) {
        if (axis == ARM_AXIS_R && error > R_DIRECT_DEG && r->move_speed_mm_s >= g_mpr[axis]/600.f) {
            /* A warm cache may already be 120 ms old. Do not grant a
             * second stale interval measured from the first setpoint. */
            p->begin_ms = now_ms - (age > status_age ? age : status_age);
            r_plan(now_ms);
            if (p->phase == R_STREAM) r_stream(now_ms,sample_ms,1U,status_ms,error);
        } else {
            profile_send(axis, now_ms,error);
        }
        return;
    }
    if (p->phase == FD_WAIT) {
        /* Staggered reads can pair bit 1 with a pre-arrival position. */
        if (axis == ARM_AXIS_R) {
            /* A drive arrival bit cannot waive the independent R dwell. */
            if ((int32_t)(sample_ms-p->settle_ms) < 0 ||
                (int32_t)(status_ms-p->settle_ms) < 0 ||
                !profile_settled(axis,pos,sample_ms,error)) return;
        } else if ((mf & 0x02U) && error <= .45f) {
            if (!p->arrived_seen) {
                p->arrived_seen = 1U;
                p->arrived_ms = status_ms;
            }
            if ((int32_t)(now_ms-age-p->arrived_ms) < 0) return;
        } else {
            p->arrived_seen = 0U;
            if ((int32_t)(now_ms-age-p->settle_ms) < 0 ||
                !profile_settled(axis, pos, now_ms-age, error)) return;
        }
    }

    profile_complete(axis,now_ms);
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
        g[axis].target_mm = 0.0f;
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
    g[axis].col_seen_busy = 0U;
    g[axis].col_poll_ms = now_ms;
    g[axis].stage_ms = now_ms;
    g[axis].flags &= (uint8_t)~(ARM_FLAG_ARRIVED | ARM_FLAG_MOVING);
    g[axis].deadline_ms = now_ms + ARM_HOMING_TIMEOUT_MS;
}

static void arm_homing_abort_if_collision(uint8_t axis)
{
    if ((g[axis].state == ARM_STATE_HOMING || g[axis].state == ARM_STATE_TRAVEL) &&
        g_cfg[axis].home_mode == ARM_HOME_MODE_COLLISION)
        (void)motor_bus_x42s_abort_homing(g_cfg[axis].addr);
}

/* X42S 原生无限位碰撞回零状态机：0 下发参数 / 1 触发回零 / 2 轮询完成 / 4 退开预紧 / 5 设零 */
static void arm_poll_homing_collision(uint8_t axis, uint32_t now_ms)
{
    uint8_t addr = g_cfg[axis].addr;
    uint8_t hf = 0U;

    switch (g[axis].homing_stage)
    {
    case 0U:
    {
        uint8_t o_dir = ((g_cfg[axis].home_dir_sign * g_cfg[axis].dir_sign) < 0) ? 1U : 0U;
        (void)motor_bus_x42s_clear_protection(addr);
        if (motor_bus_x42s_set_homing_params(addr, 0U, 2U, o_dir,
                g_cfg[axis].home_col_rpm, g_cfg[axis].home_col_timeout_ms,
                g_cfg[axis].home_col_sl_rpm, g_cfg[axis].home_col_sl_ma,
                g_cfg[axis].home_col_sl_ms, 0U) == HAL_OK)
        {
            g[axis].stage_ms = now_ms;
            g[axis].homing_stage = 1U;
        }
        else
        {
            g[axis].fault = ARM_FAULT_MOTOR;
            g[axis].state = ARM_STATE_FAULT;
        }
        break;
    }
    case 1U:
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= 80U)
        {
            motor_bus_x42s_invalidate_homing_status(addr);
            if (motor_bus_x42s_start_homing(addr, 2U, 0U) == HAL_OK)
            {
                g[axis].col_seen_busy = 0U;
                g[axis].col_poll_ms = now_ms + 80U;
                g[axis].stage_ms = now_ms;
                g[axis].homing_stage = 2U;
            }
            else
            {
                g[axis].fault = ARM_FAULT_MOTOR;
                g[axis].state = ARM_STATE_FAULT;
            }
        }
        break;
    case 2U:
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= (g_cfg[axis].home_col_timeout_ms + 2000U))
        {
            (void)motor_bus_x42s_abort_homing(addr);
            arm_issue_stop(axis);
            g[axis].fault = ARM_FAULT_TIMEOUT;
            g[axis].state = ARM_STATE_FAULT;
            break;
        }
        if ((int32_t)(now_ms - g[axis].col_poll_ms) >= 0)
        {
            g[axis].col_poll_ms = now_ms + 50U;
            (void)motor_bus_x42s_request_homing_status(addr);
        }
        if (arm_cache_homing_status(addr, &hf, 300U) != 0U)
        {
            if ((hf & 0x08U) != 0U)
            {
                (void)motor_bus_x42s_abort_homing(addr);
                arm_issue_stop(axis);
                g[axis].fault = ARM_FAULT_LIMIT;
                g[axis].state = ARM_STATE_FAULT;
            }
            else if ((hf & 0x04U) != 0U)
            {
                g[axis].col_seen_busy = 1U;
            }
            else if (g[axis].col_seen_busy != 0U ||
                     (uint32_t)(now_ms - g[axis].stage_ms) >= 400U)
            {
                if (g_cfg[axis].zero_offset_mm > 0.01f)
                {
                    g[axis].stage_ms = now_ms;
                    g[axis].homing_stage = 4U;
                }
                else
                {
                    arm_start_zero_now(axis, now_ms);
                }
            }
        }
        break;
    case 4U:
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= 200U)
        {
            float backoff = -(float)g[axis].home_dir * g_cfg[axis].zero_offset_mm;
            int32_t off = arm_mm_to_tenths(axis, backoff);
            uint16_t rpm = arm_mm_s_to_rpm(axis, g_cfg[axis].home_slow_mm_s);
            float acc_f = g_cfg[axis].accel_mm_s2 / g_mpr[axis] * 60.0f;
            uint16_t acc;
            if (acc_f < 1.0f)
                acc_f = 1.0f;
            if (acc_f > 65535.0f)
                acc_f = 65535.0f;
            acc = (uint16_t)(acc_f + 0.5f);
            (void)motor_bus_x42s_set_position(addr, off, rpm, acc, acc, 0U, 0U);
            motor_bus_x42s_invalidate_position(addr);
            g[axis].stage_ms = now_ms;
            g[axis].homing_stage = 5U;
        }
        break;
    case 5U:
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= 700U)
            arm_start_zero_now(axis, now_ms);
        break;
    default:
        break;
    }
}

/* X42S 原生无限位碰撞测程状态机：0 下发远端方向参数 / 1 启动碰撞 / 2 追踪峰值并等待停稳 / 3 对齐zero_raw并更新g_max_mm / 4 退开释放预紧 */
static void arm_poll_travel_collision(uint8_t axis, uint32_t now_ms)
{
    uint8_t addr = g_cfg[axis].addr;
    int8_t far_dir = (int8_t)(-g_cfg[axis].home_dir_sign);
    uint8_t o_dir = ((far_dir * g_cfg[axis].dir_sign) < 0) ? 1U : 0U;
    int32_t pos = 0;
    uint8_t hf = 0U;

    switch (g[axis].travel_stage)
    {
    case 0U:
    {
        uint16_t sl_ma = (axis == ARM_AXIS_Z) ? ARM_Z_TRAVEL_COLLISION_SL_MA
                         : ((axis == ARM_AXIS_X) ? ARM_X_TRAVEL_COLLISION_SL_MA : g_cfg[axis].home_col_sl_ma);
        uint16_t sl_ms = (axis == ARM_AXIS_Z) ? ARM_Z_TRAVEL_COLLISION_SL_MS
                         : ((axis == ARM_AXIS_X) ? ARM_X_TRAVEL_COLLISION_SL_MS : g_cfg[axis].home_col_sl_ms);
        (void)motor_bus_x42s_clear_protection(addr);
        if (motor_bus_x42s_set_homing_params(addr, 0U, 2U, o_dir,
                g_cfg[axis].home_col_rpm, g_cfg[axis].home_col_timeout_ms,
                g_cfg[axis].home_col_sl_rpm, sl_ma,
                sl_ms, 0U) == HAL_OK)
        {
            g[axis].stage_ms = now_ms;
            g[axis].travel_deadline_ms = now_ms + g_cfg[axis].home_col_timeout_ms + 4000U;
            g[axis].travel_stage = 1U;
        }
        else
        {
            g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
            g[axis].fault = ARM_FAULT_MOTOR;
            g[axis].state = ARM_STATE_FAULT;
        }
        break;
    }
    case 1U:
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= 80U)
        {
            motor_bus_x42s_invalidate_homing_status(addr);
            if (motor_bus_x42s_start_homing(addr, 2U, 0U) == HAL_OK)
            {
                g[axis].col_seen_busy = 0U;
                g[axis].col_poll_ms = now_ms + 60U;
                g[axis].next_pos_ms = now_ms + 30U;
                g[axis].stage_ms = now_ms;
                g[axis].travel_peak_mm = g[axis].pos_mm;
                g[axis].travel_stage = 2U;
            }
            else
            {
                g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[axis].fault = ARM_FAULT_MOTOR;
                g[axis].state = ARM_STATE_FAULT;
            }
        }
        break;
    case 2U:
        if ((int32_t)(now_ms - g[axis].travel_deadline_ms) >= 0)
        {
            (void)motor_bus_x42s_abort_homing(addr);
            arm_issue_stop(axis);
            g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
            g[axis].fault = ARM_FAULT_TIMEOUT;
            g[axis].state = ARM_STATE_FAULT;
            break;
        }
        if ((int32_t)(now_ms - g[axis].next_pos_ms) >= 0)
        {
            g[axis].next_pos_ms = now_ms + 30U;
            (void)motor_bus_x42s_request_position(addr);
            if (arm_cache_position(addr, &pos, 200U) != 0U)
            {
                float mm = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
                if (mm > g[axis].travel_peak_mm && mm < 500.0f)
                {
                    g[axis].travel_peak_mm = mm;
                    g[axis].pos_tenths = pos;
                    g[axis].pos_mm = mm;
                }
            }
        }
        if ((int32_t)(now_ms - g[axis].col_poll_ms) >= 0)
        {
            g[axis].col_poll_ms = now_ms + 50U;
            (void)motor_bus_x42s_request_homing_status(addr);
        }
        if (arm_cache_homing_status(addr, &hf, 300U) != 0U)
        {
            if ((hf & 0x08U) != 0U)
            {
                (void)motor_bus_x42s_abort_homing(addr);
                arm_issue_stop(axis);
                g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[axis].fault = ARM_FAULT_LIMIT;
                g[axis].state = ARM_STATE_FAULT;
            }
            else if ((hf & 0x04U) != 0U)
            {
                g[axis].col_seen_busy = 1U;
            }
            else if (g[axis].col_seen_busy != 0U ||
                     (uint32_t)(now_ms - g[axis].stage_ms) >= 400U)
            {
                motor_bus_x42s_invalidate_position(addr);
                g[axis].stage_ms = now_ms;
                g[axis].next_pos_ms = now_ms + 50U;
                g[axis].travel_stage = 3U;
            }
        }
        break;
    case 3U:
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= 1500U)
        {
            arm_issue_stop(axis);
            g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
            g[axis].fault = ARM_FAULT_MOTOR;
            g[axis].state = ARM_STATE_FAULT;
            break;
        }
        if ((int32_t)(now_ms - g[axis].next_pos_ms) >= 0)
        {
            g[axis].next_pos_ms = now_ms + 50U;
            (void)motor_bus_x42s_request_position(addr);
        }
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= 150U &&
            arm_cache_position(addr, &pos, 200U) != 0U)
        {
            float mm_after = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
            float far_mm;
            float safe_max_mm;
            if (g[axis].travel_peak_mm >= 15.0f &&
                mm_after >= g[axis].travel_peak_mm - 5.0f && mm_after < 500.0f)
            {
                far_mm = (mm_after > g[axis].travel_peak_mm) ? mm_after : g[axis].travel_peak_mm;
            }
            else
            {
                /* X42S 在远端碰撞完成时可能将内部编码器清零，按峰值反推 zero_raw */
                far_mm = g[axis].travel_peak_mm;
                g[axis].zero_raw = pos - arm_mm_to_tenths(axis, far_mm);
            }
            safe_max_mm = far_mm - g_cfg[axis].zero_offset_mm;
            if (safe_max_mm < 20.0f || safe_max_mm > 500.0f)
            {
                g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[axis].fault = ARM_FAULT_LIMIT;
                g[axis].state = ARM_STATE_FAULT;
                break;
            }
            g_max_mm[axis] = safe_max_mm;
            g[axis].pos_tenths = pos;
            g[axis].pos_mm = far_mm;
            if (g_cfg[axis].zero_offset_mm > 0.01f)
            {
                float backoff = -(float)far_dir * g_cfg[axis].zero_offset_mm;
                int32_t off = arm_mm_to_tenths(axis, backoff);
                uint16_t rpm = arm_mm_s_to_rpm(axis, g_cfg[axis].home_slow_mm_s);
                float acc_f = g_cfg[axis].accel_mm_s2 / g_mpr[axis] * 60.0f;
                uint16_t acc;
                if (acc_f < 1.0f)
                    acc_f = 1.0f;
                if (acc_f > 65535.0f)
                    acc_f = 65535.0f;
                acc = (uint16_t)(acc_f + 0.5f);
                (void)motor_bus_x42s_set_position(addr, off, rpm, acc, acc, 0U, 0U);
                motor_bus_x42s_invalidate_position(addr);
            }
            g[axis].stage_ms = now_ms;
            g[axis].next_pos_ms = now_ms + 200U;
            g[axis].travel_stage = 4U;
        }
        break;
    case 4U:
        if ((int32_t)(now_ms - g[axis].next_pos_ms) >= 0)
        {
            g[axis].next_pos_ms = now_ms + 100U;
            (void)motor_bus_x42s_request_position(addr);
        }
        if ((uint32_t)(now_ms - g[axis].stage_ms) >= 700U)
        {
            if (arm_cache_position(addr, &pos, 300U) != 0U)
            {
                g[axis].pos_tenths = pos;
                g[axis].pos_mm = arm_tenths_to_mm(axis, pos - g[axis].zero_raw);
            }
            else
            {
                g[axis].pos_mm = g_max_mm[axis];
            }
            g[axis].target_mm = g[axis].pos_mm;
            g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
            g[axis].flags |= ARM_FLAG_ARRIVED;
            g[axis].next_pos_ms = now_ms;
            g[axis].state = ARM_STATE_READY;
        }
        break;
    default:
        break;
    }
}

/* ---------------- 单轴状态机 ---------------- */

/* Only Z uses the F429 seeker. The drive never owns a homing profile.
 * Times use fresh bus groups and positive command acknowledgements. */
enum {
    /* Retain the deployed 0x86 meanings. 08 is the new brake check. */
    Z_IDLE = 0, Z_RECHECK = 1, Z_SEEK = 2, Z_RETURN = 3, Z_ZERO = 4,
    Z_DONE = 5, Z_PRECHECK = 7, Z_BRAKE = 8,
    Z_ACK_ERROR = 0x82, Z_NO_FEEDBACK = 0x87, Z_TIMEOUT = 0x88,
    Z_UNSTABLE = 0x8A, Z_RETURN_TIMEOUT = 0x8B, Z_OVER_RETURN = 0x8C,
    Z_ZERO_ERROR = 0x8D, Z_ABORTED = 0x8E, Z_FALL = 0x8F,
    Z_TRIP_DISABLED = 0x92, Z_DISABLED = 0x93, Z_PROTECTED = 0x94
};
static struct {
    uint8_t active, detail, count;
    uint16_t retreat_cmm;
    uint32_t entered, last_ms, sample, pos_seq, window_ms;
    int32_t pos_start, peak, low, high, contact, pos_top, pos_backoff;
} zs;

static void z_fault(uint8_t detail)
{
    arm_axis_rt_t *a = &g[ARM_AXIS_Z];
    (void)motor_bus_z_end(1U); /* invalidate the mailbox, then priority FE */
    zs.active = 0U;
    zs.detail = detail;
    a->homed = a->zero_as_max = a->zero_pending = a->want_home = 0U;
    a->flags &= (uint8_t)~(ARM_FLAG_HOMED | ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
    a->fault = detail == Z_ABORTED ? ARM_FAULT_ABORTED :
        (detail == Z_TIMEOUT || detail == Z_RETURN_TIMEOUT ? ARM_FAULT_TIMEOUT : ARM_FAULT_MOTOR);
    a->state = ARM_STATE_FAULT;
}

static void z_enter(uint8_t stage, uint32_t now_ms, HAL_StatusTypeDef sent)
{
    if (sent != HAL_OK) {
        z_fault(Z_ACK_ERROR);
        return;
    }
    zs.detail = stage;
    zs.count = 0U;
    zs.entered = zs.last_ms = now_ms;
    zs.sample = zs.pos_seq = 0U;
}

static void z_begin(void)
{
    arm_axis_rt_t *a = &g[ARM_AXIS_Z];
    memset(&zs, 0, sizeof(zs));
    zs.active = 1U;
    a->flags &= (uint8_t)~(ARM_FLAG_HOMED | ARM_FLAG_ARRIVED | ARM_FLAG_MOVING);
    a->homed = a->zero_as_max = a->zero_pending = a->want_home = 0U;
    a->move_issued = 0U;
    a->state = ARM_STATE_HOMING;
    a->fault = ARM_FAULT_NONE;
    /* Check before 0E as well: never erase a latched fault to pass entry. */
    z_enter(Z_PRECHECK, HAL_GetTick(), motor_bus_z_begin());
}

/* Widen before subtracting signed multi-turn encoder values. */
static float z_distance(int32_t to, int32_t from)
{
    return (float)((int64_t)to - from) * (float)ARM_Z_DIR_SIGN *
           g_mpr[ARM_AXIS_Z] / ARM_TENTHS_PER_REV;
}

static void z_check_position(int32_t pos)
{
    g[ARM_AXIS_Z].pos_tenths = pos;
    if (zs.detail == Z_SEEK) {
        if (z_distance(pos, zs.peak) > 0.0f) zs.peak = pos;
        if (z_distance(zs.peak, pos) > 3.0f) z_fault(Z_FALL);
    } else if (zs.detail == Z_BRAKE || zs.detail == Z_RETURN) {
        float mm = z_distance(zs.detail == Z_BRAKE ? zs.contact : zs.pos_top, pos);
        zs.retreat_cmm = mm <= 0.0f ? 0U :
            (mm >= 655.35f ? 65535U : (uint16_t)(mm * 100.0f + 0.5f));
        if (mm > 2.2f || z_distance(zs.contact, pos) > 2.2f)
            z_fault(Z_OVER_RETURN);
        else if (mm < -0.25f)
            z_fault(Z_UNSTABLE);
    }
}

static void z_contact(const motor_bus_z_feedback_t *s, uint32_t now_ms)
{
    int32_t pos = s->position;
    if ((uint32_t)(s->sampled_ms - s->command_ms) < ARM_Z_SEEK_RAMP_MS ||
        s->rpm_abs_x10 > 50U) {
        zs.count = 0U;
        return;
    }
    if (pos < zs.low) zs.low = pos;
    if (pos > zs.high) zs.high = pos;
    /* Whole-window span, not just a small increment on each tick. */
    if (!zs.count || fabsf(z_distance(zs.high, zs.low)) >= 0.15f) {
        zs.window_ms = s->sampled_ms;
        zs.low = zs.high = pos;
        zs.count = 1U;
        return;
    }
    ++zs.count;
    if (zs.count >= 3U && (uint32_t)(s->sampled_ms - zs.window_ms) >= ARM_Z_SEEK_CONTACT_MS) {
        zs.contact = pos;
        z_enter(Z_BRAKE, now_ms, motor_bus_x42s_stop(ARM_Z_MOTOR_ADDR, 0U));
    }
}

static void z_brake(const motor_bus_z_feedback_t *s, uint32_t now_ms)
{
    if ((uint32_t)(s->sampled_ms - s->command_ms) < ARM_Z_SEEK_SETTLE_MS ||
        s->rpm_abs_x10 > 5U) {
        zs.count = 0U;
        return;
    }
    if (!zs.count || fabsf(z_distance(s->position, zs.pos_top)) >= 0.10f) {
        zs.count = 1U;
        zs.pos_top = s->position;
        return;
    }
    zs.pos_top = s->position;
    int64_t goal = (int64_t)zs.pos_top - arm_mm_to_tenths(ARM_AXIS_Z, ARM_Z_ZERO_OFFSET_MM);
    if (goal > INT32_MAX || goal < -INT32_MAX ||
        z_distance(zs.contact, zs.pos_top) + ARM_Z_ZERO_OFFSET_MM > 2.2f) {
        z_fault(Z_UNSTABLE);
        return;
    }
    zs.pos_backoff = (int32_t)goal;
    uint16_t rpm_x10 = (uint16_t)(ARM_Z_HOMING_SLOW_MM_S * 600.0f / g_mpr[ARM_AXIS_Z] + 0.5f);
    z_enter(Z_RETURN, now_ms, motor_bus_z_backoff_absolute(zs.pos_backoff, rpm_x10));
}

static void z_poll(void)
{
    arm_axis_rt_t *a = &g[ARM_AXIS_Z];
    motor_bus_z_feedback_t s;
    motor_bus_z_feedback(&s);
    uint32_t now_ms = HAL_GetTick(); /* a bus preemption may be newer than the arm tick */
    if (s.bad_flags) {
        z_fault(s.bad_flags == 9U ? Z_TRIP_DISABLED :
                (s.bad_flags == 8U ? Z_PROTECTED : Z_DISABLED));
        return;
    }
    if (s.cancelled || safety_is_estop()) { z_fault(Z_ABORTED); return; }
    if (s.failed) { z_fault(Z_ACK_ERROR); return; }
    if (s.command_pending) {
        if ((uint32_t)(now_ms - zs.entered) >= 100U) z_fault(Z_ACK_ERROR);
        return;
    }
    /* Inspect a matched 36 immediately even if the 35 reply is lost. */
    if (s.pos_seq != zs.pos_seq) {
        zs.pos_seq = s.pos_seq;
        z_check_position(s.latest_pos);
        if (!zs.active) return;
    }
    uint32_t elapsed = now_ms - s.command_ms;
    if (zs.detail == Z_SEEK && elapsed >= ARM_Z_SEEK_TIMEOUT_MS) { z_fault(Z_TIMEOUT); return; }
    if (zs.detail == Z_BRAKE && elapsed >= 800U) { z_fault(Z_UNSTABLE); return; }
    if (zs.detail == Z_RETURN && elapsed >= ARM_Z_SEEK_BACKOFF_MS) { z_fault(Z_RETURN_TIMEOUT); return; }
    if (zs.detail == Z_ZERO && elapsed >= ARM_ZERO_WAIT_MS) { z_fault(Z_ZERO_ERROR); return; }
    if ((uint32_t)(now_ms - zs.last_ms) >= 100U) { z_fault(Z_NO_FEEDBACK); return; }
    if (!s.sample || s.sample == zs.sample || s.sample_pos_seq != s.pos_seq) return;
    if (s.sample != zs.sample + 1U || (uint32_t)(s.sampled_ms - zs.last_ms) >= 2U * ARM_Z_SEEK_SAMPLE_MS)
        zs.count = 0U;
    zs.sample = s.sample;
    zs.last_ms = s.sampled_ms;
    switch (zs.detail) {
    case Z_PRECHECK:
        z_enter(Z_RECHECK, now_ms, motor_bus_x42s_clear_protection(ARM_Z_MOTOR_ADDR));
        break;
    case Z_RECHECK:
        zs.pos_start = zs.peak = s.position;
        a->flags |= ARM_FLAG_MOVING;
        z_enter(Z_SEEK, now_ms, motor_bus_x42s_set_velocity(ARM_Z_MOTOR_ADDR,
            g_cfg[ARM_AXIS_Z].home_dir_sign * g_cfg[ARM_AXIS_Z].dir_sign * ARM_Z_SEEK_RPM,
            ARM_Z_SEEK_ACCEL_RPM_S, 0U));
        break;
    case Z_SEEK:
        z_contact(&s, now_ms);
        break;
    case Z_BRAKE:
        z_brake(&s, now_ms);
        break;
    case Z_RETURN:
        if ((s.flags & 2U) && s.rpm_abs_x10 <= 5U &&
            fabsf(z_distance(s.position, zs.pos_backoff)) <= 0.25f) {
            if (++zs.count >= 2U) {
                motor_bus_x42s_invalidate_position(ARM_Z_MOTOR_ADDR);
                z_enter(Z_ZERO, now_ms, motor_bus_x42s_clear_position(ARM_Z_MOTOR_ADDR));
            }
        } else zs.count = 0U;
        break;
    case Z_ZERO:
        if (s.position >= -ARM_ZERO_TOL_TENTHS && s.position <= ARM_ZERO_TOL_TENTHS &&
            s.rpm_abs_x10 <= 5U) {
            if (motor_bus_z_end(0U) != HAL_OK) { z_fault(Z_ABORTED); return; }
            a->pos_tenths = s.position;
            a->zero_raw = s.position - arm_mm_to_tenths(ARM_AXIS_Z, g_max_mm[ARM_AXIS_Z]);
            a->pos_mm = a->target_mm = g_max_mm[ARM_AXIS_Z];
            a->homed = a->zero_as_max = 1U;
            a->flags |= ARM_FLAG_HOMED;
            a->flags &= (uint8_t)~(ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
            a->next_pos_ms = now_ms;
            a->state = ARM_STATE_READY;
            zs.active = 0U;
            zs.detail = Z_DONE;
        }
        break;
    default: z_fault(Z_ACK_ERROR); break;
    }
}

static void arm_poll_axis(uint8_t axis, uint32_t now_ms)
{
    uint8_t addr = g_cfg[axis].addr;
    int32_t pos = 0;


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
                g[axis].state == ARM_STATE_HOMING || g[axis].state == ARM_STATE_VEL)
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
             g[axis].state == ARM_STATE_VEL ||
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
        if (axis == ARM_AXIS_Z && zs.active) {
            z_poll();
            break;
        }
        if (g[axis].zero_pending != 0U)
        {
            arm_zero_check(axis, now_ms);
            break;
        }
        if ((int32_t)(now_ms - g[axis].deadline_ms) >= 0)
        {
            arm_homing_abort_if_collision(axis);
            arm_issue_stop(axis);
            g[axis].fault = ARM_FAULT_TIMEOUT;
            g[axis].state = ARM_STATE_FAULT;
            break;
        }
        if (g_cfg[axis].home_mode == ARM_HOME_MODE_COLLISION)
        {
            arm_poll_homing_collision(axis, now_ms);
            break;
        }
        if (g_cfg[axis].home_mode == ARM_HOME_MODE_SOFT || g_cfg[axis].sw_enabled == 0U)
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
        profile_move(axis, now_ms);
        break;


    case ARM_STATE_TRAVEL:
        if (g_cfg[axis].lim_enabled == 0U &&
            g_cfg[axis].home_mode == ARM_HOME_MODE_COLLISION &&
            axis != ARM_AXIS_Z)
        {
            arm_poll_travel_collision(axis, now_ms);
            break;
        }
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
            /* 碰到另一端限位：停车回就绪并更新软上限，不报故障（校准用） */
            if (arm_limit_active(axis) != 0U)
            {
                arm_issue_stop(axis);
                g[axis].travel_started = 0U;
                if (g[axis].pos_mm >= 10.0f && g[axis].pos_mm <= 500.0f)
                    g_max_mm[axis] = g[axis].pos_mm;
                g[axis].target_mm = g[axis].pos_mm;
                g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[axis].next_pos_ms = now_ms;
                g[axis].state = ARM_STATE_READY;
            }
            else if ((int32_t)(now_ms - g[axis].travel_deadline_ms) >= 0)
            {
                arm_issue_stop(axis);
                g[axis].travel_started = 0U;
                g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
                g[axis].fault = ARM_FAULT_TIMEOUT;
                g[axis].state = ARM_STATE_FAULT;
            }
        }
        break;

    case ARM_STATE_JOG:
        if (axis == ARM_AXIS_R && !manual_r_height_ok()) {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            g[axis].jog_started = 0U;
            profile_fault(axis, ARM_FAULT_ABORTED);
            break;
        }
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

    case ARM_STATE_VEL:
    {
        float v_des;
        float lo_lim;
        float hi_lim;
        float max_dv;
        if ((int32_t)(now_ms - g[axis].next_pos_ms) >= 0)
        {
            uint32_t live_age = 0U;
            int32_t live_pos = 0;
            g[axis].next_pos_ms = now_ms + ARM_VEL_POS_POLL_MS;
            (void)motor_bus_x42s_request_position(addr);
            if (motor_bus_x42s_get_position(addr, &live_pos, &live_age) != 0U &&
                live_age <= 200U)
            {
                g[axis].pos_tenths = live_pos;
                g[axis].pos_mm = arm_tenths_to_mm(axis, live_pos - g[axis].zero_raw);
            }
        }
        if (axis == ARM_AXIS_R && !manual_r_height_ok())
        {
            g[axis].vel_target_mm_s = g[axis].vel_applied_mm_s = 0.0f;
            g[axis].vel_last_rpm_x10 = 0;
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            profile_fault(axis, ARM_FAULT_ABORTED);
            break;
        }
        if ((int32_t)(now_ms - g[axis].vel_expire_ms) >= 0)
            g[axis].vel_target_mm_s = 0.0f;

        v_des = g[axis].vel_target_mm_s;
        lo_lim = g_cfg[axis].min_mm + ARM_VEL_SOFT_MARGIN;
        hi_lim = g_max_mm[axis] - ARM_VEL_SOFT_MARGIN;
        if (v_des > 0.0f)
        {
            float d_hi = hi_lim - g[axis].pos_mm;
            float v_cap = (d_hi <= 0.0f) ? 0.0f : sqrtf(2.0f * g[axis].vel_accel_mm_s2 * d_hi);
            if (v_des > v_cap)
                v_des = v_cap;
        }
        else if (v_des < 0.0f)
        {
            float d_lo = g[axis].pos_mm - lo_lim;
            float v_cap = (d_lo <= 0.0f) ? 0.0f : -sqrtf(2.0f * g[axis].vel_accel_mm_s2 * d_lo);
            if (v_des < v_cap)
                v_des = v_cap;
        }

        max_dv = g[axis].vel_accel_mm_s2 * 0.01f;
        if (fabsf(v_des) < fabsf(g[axis].vel_applied_mm_s) ||
            (v_des * g[axis].vel_applied_mm_s) < 0.0f)
            max_dv *= 1.5f;

        if (g[axis].vel_applied_mm_s < v_des)
        {
            g[axis].vel_applied_mm_s += max_dv;
            if (g[axis].vel_applied_mm_s > v_des)
                g[axis].vel_applied_mm_s = v_des;
        }
        else if (g[axis].vel_applied_mm_s > v_des)
        {
            g[axis].vel_applied_mm_s -= max_dv;
            if (g[axis].vel_applied_mm_s < v_des)
                g[axis].vel_applied_mm_s = v_des;
        }

        if (fabsf(v_des) < 0.05f && fabsf(g[axis].vel_applied_mm_s) < ARM_VEL_STOP_EPS)
        {
            arm_issue_stop(axis);
            g[axis].vel_applied_mm_s = 0.0f;
            g[axis].vel_target_mm_s = 0.0f;
            g[axis].vel_last_rpm_x10 = 0;
            g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
            g[axis].target_mm = g[axis].pos_mm;
            g[axis].move_speed_mm_s = 0.0f;
            g[axis].next_pos_ms = now_ms;
            g[axis].state = ARM_STATE_READY;
            break;
        }

        if (g[axis].vel_tx_ms == 0U || (int32_t)(now_ms - g[axis].vel_tx_ms) >= 0)
        {
            float motor_vel = g[axis].vel_applied_mm_s * (float)g_cfg[axis].dir_sign;
            float rpm_x10_f = motor_vel / g_mpr[axis] * 600.0f;
            int16_t rpm_x10 = (int16_t)(rpm_x10_f >= 0.0f ? rpm_x10_f + 0.5f : rpm_x10_f - 0.5f);
            float ramp_f = g[axis].vel_accel_mm_s2 * 1.5f / g_mpr[axis] * 60.0f;
            uint16_t ramp;
            if (rpm_x10 == 0 && fabsf(g[axis].vel_applied_mm_s) >= ARM_VEL_STOP_EPS)
                rpm_x10 = (motor_vel >= 0.0f) ? 1 : -1;
            if (ramp_f < 30.0f)
                ramp_f = 30.0f;
            if (ramp_f > 65535.0f)
                ramp_f = 65535.0f;
            ramp = (uint16_t)(ramp_f + 0.5f);
            (void)motor_bus_x42s_set_velocity_x10(addr, rpm_x10, ramp, 0U);
            g[axis].vel_last_rpm_x10 = rpm_x10;
            g[axis].vel_tx_ms = now_ms + ARM_VEL_TX_PERIOD_MS;
        }
        g[axis].move_speed_mm_s = fabsf(g[axis].vel_applied_mm_s);
        g[axis].target_mm = g[axis].pos_mm;
        break;
    }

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

    if (op == ARM_CMD_STOP || op == ARM_CMD_CLEAR_FAULT) profile_clear_detail(axis);
    if (axis == ARM_AXIS_Z && zs.active) {
        if (op == ARM_CMD_STOP) z_fault(Z_ABORTED);
        else g[axis].last_reject = ARM_REJECT_STATE;
        return;
    }
    if (g[axis].state == ARM_STATE_MOVING) {
        /* A calibration or reinitialization must not strand an active drive target. */
        if (op == ARM_CMD_JOG || op == ARM_CMD_SET_VEL || op == ARM_CMD_TRAVEL_TEST ||
            op == ARM_CMD_HOME || op == ARM_CMD_SET_ZERO || op == ARM_CMD_CLEAR_FAULT ||
            op == ARM_CMD_SET_MM_PER_REV) {
            g[axis].last_reject = ARM_REJECT_STATE;
            return;
        }
        if (op == ARM_CMD_SET_MAX_MM && target_0p01mm >= 100 && target_0p01mm <= 50000 &&
            (float)target_0p01mm/100.0f < g_max_mm[axis]) profile_fault(axis, ARM_FAULT_LIMIT);
    }
    if ((safety_is_estop() || (r_stop_pending & (1U<<axis)) ||
         (op == ARM_CMD_MOVE_ABS && motor_bus_chassis_moving())) &&
        (op == ARM_CMD_MOVE_ABS || op == ARM_CMD_SET_VEL || op == ARM_CMD_JOG)) {
        g[axis].last_reject = ARM_REJECT_STATE;
        return;
    }
    switch (op)
    {
    case ARM_CMD_SET_ROTATE_MIN_Z:
        /* Configuration only: valid even before Z and R have been homed. */
        if (axis != ARM_AXIS_R || target_0p01mm < 0 || target_0p01mm > 22000)
        {
            g[axis].last_reject = ARM_REJECT_STATE;
            break;
        }
        g_r_safe_z_mm = (float)target_0p01mm / 100.0f;
        g[axis].last_reject = ARM_REJECT_NONE;
        break;
    case ARM_CMD_HOME:
        if (axis == ARM_AXIS_Z && arm_r_is_rotating() != 0U)
        {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            break;
        }
        g[axis].last_reject = ARM_REJECT_NONE;
        if (axis == ARM_AXIS_Z) {
            if (g[axis].state != ARM_STATE_READY || safety_is_estop()) {
                g[axis].last_reject = ARM_REJECT_STATE;
                break;
            }
            z_begin();
            break;
        }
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
        /* Streaming R brakes before replanning. Native FD remains replaceable. */
        if ((g[axis].state != ARM_STATE_READY && g[axis].state != ARM_STATE_MOVING) ||
            g[axis].homed == 0U)
        {
            g[axis].last_reject = (g[axis].homed == 0U) ? ARM_REJECT_UNHOMED : ARM_REJECT_STATE;
            break;
        }
        mm = (float)target_0p01mm / 100.0f;
        if (mm < g_cfg[axis].min_mm)
            mm = g_cfg[axis].min_mm;
        if (mm > g_max_mm[axis])
            mm = g_max_mm[axis];
        if (axis == ARM_AXIS_R && arm_can_start_r() == 0U)
        {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            break;
        }
        if (axis == ARM_AXIS_Z && mm < g_r_safe_z_mm && arm_r_is_rotating() != 0U)
        {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            break;
        }
        g[axis].last_reject = ARM_REJECT_NONE;
        profile_clear_detail(axis);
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
        if (axis == ARM_AXIS_Z && g[axis].state == ARM_STATE_FAULT && !g[axis].homed) {
            arm_issue_stop(axis); /* do not restart INIT and enable after a failed seek */
            break;
        }
        arm_homing_abort_if_collision(axis);
        arm_issue_stop(axis);
        g[axis].move_issued = 0U;
        g[axis].vel_target_mm_s = 0.0f;
        g[axis].vel_applied_mm_s = 0.0f;
        g[axis].vel_last_rpm_x10 = 0;
        g[axis].flags &= (uint8_t)~ARM_FLAG_MOVING;
        g[axis].state = (g[axis].homed != 0U) ? ARM_STATE_READY : ARM_STATE_INIT;
        if (g[axis].state == ARM_STATE_READY) g[axis].fault = ARM_FAULT_NONE;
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
        /* 行程校准：无反向限位开关时仅水平 X 轴支持无限位碰撞测程；Z 轴无自锁会坠落，禁止碰撞测程 */
        if ((g_cfg[axis].lim_enabled == 0U &&
             (g_cfg[axis].home_mode != ARM_HOME_MODE_COLLISION || axis == ARM_AXIS_Z)) ||
            g[axis].state != ARM_STATE_READY || g[axis].homed == 0U)
        {
            g[axis].last_reject = (g[axis].homed == 0U) ? ARM_REJECT_UNHOMED : ARM_REJECT_STATE;
            break;
        }
        g[axis].last_reject = ARM_REJECT_NONE;
        g[axis].move_speed_mm_s = (g[axis].req_speed_0p1 > 0)
                                     ? (float)g[axis].req_speed_0p1 / 10.0f
                                     : g_cfg[axis].speed_mm_s * 0.5f;
        g[axis].travel_started = 0U;
        g[axis].travel_stage = 0U;
        g[axis].travel_peak_mm = g[axis].pos_mm;
        g[axis].col_seen_busy = 0U;
        g[axis].flags &= (uint8_t)~ARM_FLAG_ARRIVED;
        g[axis].flags |= ARM_FLAG_MOVING;
        g[axis].state = ARM_STATE_TRAVEL;
        break;

    case ARM_CMD_SET_MM_PER_REV:
    {
        /* target 字段单位为 0.01 mm/rev，范围 5.00 ~ 500.00 mm/rev */
        if (target_0p01mm >= 500 && target_0p01mm <= 50000)
        {
            float next_mpr = (float)target_0p01mm / 100.0f;
            if (axis == ARM_AXIS_Z && g[axis].homed && g[axis].zero_as_max) {
                int32_t old_span = arm_mm_to_tenths(axis, g_max_mm[axis]);
                g_mpr[axis] = next_mpr;
                g[axis].zero_raw += old_span - arm_mm_to_tenths(axis, g_max_mm[axis]);
            } else g_mpr[axis] = next_mpr;
            g[axis].pos_mm = arm_tenths_to_mm(axis, g[axis].pos_tenths - g[axis].zero_raw);
        }
        break;
    }

    case ARM_CMD_SET_MAX_MM:
    {
        /* target 单位 0.01mm，范围 1.00 ~ 500.00mm */
        if (target_0p01mm >= 100 && target_0p01mm <= 50000)
        {
            float next_max = (float)target_0p01mm / 100.0f;
            if (axis == ARM_AXIS_Z && g[axis].homed && g[axis].zero_as_max) {
                /* Subtract rounded spans to keep the physical top invariant
                 * across repeated sub-encoder-step limit edits. */
                int32_t delta = arm_mm_to_tenths(axis, g_max_mm[axis]) -
                                arm_mm_to_tenths(axis, next_max);
                g[axis].zero_raw += delta;
                g[axis].pos_mm = arm_tenths_to_mm(axis, g[axis].pos_tenths - g[axis].zero_raw);
                g[axis].target_mm += next_max - g_max_mm[axis];
                if (g[axis].target_mm < g_cfg[axis].min_mm)
                    g[axis].target_mm = g_cfg[axis].min_mm;
            }
            g_max_mm[axis] = next_max;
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
        float dest_mm;
        if (delta > lim)
            delta = lim;
        if (delta < -lim)
            delta = -lim;
        dest_mm = g[axis].pos_mm + (float)delta / 100.0f;
        if (dest_mm < g_cfg[axis].min_mm)
            delta = (int32_t)((g_cfg[axis].min_mm - g[axis].pos_mm) * 100.0f);
        else if (dest_mm > g_max_mm[axis])
            delta = (int32_t)((g_max_mm[axis] - g[axis].pos_mm) * 100.0f);
        dest_mm = g[axis].pos_mm + (float)delta / 100.0f;
        if (axis == ARM_AXIS_R && arm_can_start_r() == 0U)
        {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            break;
        }
        if (axis == ARM_AXIS_Z && dest_mm < g_r_safe_z_mm && arm_r_is_rotating() != 0U)
        {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            break;
        }
        g[axis].last_reject = ARM_REJECT_NONE;
        g[axis].jog_delta = delta;
        g[axis].jog_started = 0U;
        g[axis].flags &= (uint8_t)~ARM_FLAG_ARRIVED;
        g[axis].state = ARM_STATE_JOG;
        break;
    }

    case ARM_CMD_SET_ZERO:
        if (axis == ARM_AXIS_Z) {
            if (g[axis].state != ARM_STATE_READY || safety_is_estop() || arm_r_is_rotating()) {
                g[axis].last_reject = ARM_REJECT_STATE;
                break;
            }
            memset(&zs, 0, sizeof(zs));
            g[axis].zero_as_max = g[axis].homed = 0U;
            g[axis].flags &= (uint8_t)~ARM_FLAG_HOMED;
        }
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

    case ARM_CMD_SET_VEL:
    {
        float vel;
        float max_v;
        if (g[axis].homed == 0U ||
            (g[axis].state != ARM_STATE_READY && g[axis].state != ARM_STATE_VEL))
        {
            g[axis].last_reject = (g[axis].homed == 0U) ? ARM_REJECT_UNHOMED : ARM_REJECT_STATE;
            break;
        }
        vel = (float)target_0p01mm / 100.0f;
        max_v = arm_vel_max_speed(axis);
        if (vel > max_v)
            vel = max_v;
        if (vel < -max_v)
            vel = -max_v;
        if (axis == ARM_AXIS_R && arm_can_start_r() == 0U)
        {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            if (g[axis].state == ARM_STATE_VEL)
                g[axis].vel_target_mm_s = 0.0f;
            break;
        }
        if (axis == ARM_AXIS_Z && vel < 0.0f &&
            g[ARM_AXIS_Z].pos_mm <= g_r_safe_z_mm + 1.0f &&
            arm_r_is_rotating() != 0U)
        {
            g[axis].last_reject = ARM_REJECT_Z_LOW;
            if (g[axis].state == ARM_STATE_VEL)
                g[axis].vel_target_mm_s = 0.0f;
            break;
        }
        g[axis].last_reject = ARM_REJECT_NONE;
        if (g[axis].state == ARM_STATE_READY && fabsf(vel) < 0.05f)
            break;
        g[axis].vel_target_mm_s = vel;
        g[axis].vel_accel_mm_s2 = (g[axis].req_accel_mm_s2 > 0U)
                                      ? (float)g[axis].req_accel_mm_s2
                                      : arm_vel_default_accel(axis);
        g[axis].vel_expire_ms = HAL_GetTick() + ARM_VEL_WATCHDOG_MS;
        if (g[axis].state == ARM_STATE_READY)
        {
            g[axis].vel_applied_mm_s = 0.0f;
            g[axis].vel_last_rpm_x10 = 0;
            g[axis].vel_tx_ms = 0U;
            g[axis].next_pos_ms = HAL_GetTick();
            g[axis].flags &= (uint8_t)~ARM_FLAG_ARRIVED;
            g[axis].flags |= ARM_FLAG_MOVING;
            g[axis].state = ARM_STATE_VEL;
        }
        break;
    }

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
        memset(profiles, 0, sizeof(profiles));
        memset(&rs, 0, sizeof(rs));
        last_profile_fault = 0U;
        r_stop_pending = 0U;
        g_r_safe_z_mm = ARM_R_SAFE_Z_MIN_MM;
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
                arm_multi_q = osMessageQueueNew(2U, sizeof(arm_multi_item_t), NULL);
        }
    }
    if (arm_multi_q == NULL) return 0U;
    for (i = 0U; i < ARM_AXIS_COUNT; ++i) {
        if (arm_cmd_q[i] == NULL) return 0U;
    }
    memset(g, 0, sizeof(g));
    memset(&zs, 0, sizeof(zs));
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
            g[i].state == ARM_STATE_JOG || g[i].state == ARM_STATE_TRAVEL ||
            g[i].state == ARM_STATE_VEL)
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
    status->last_reject = g[axis].last_reject;
    status->profile_fault_detail = g[axis].profile_fault_detail;
    status->profile_fault_mf = g[axis].profile_fault_mf;
    status->z_home_detail = axis == ARM_AXIS_Z ? zs.detail : 0U;
    status->z_return_cmm = axis == ARM_AXIS_Z ? zs.retreat_cmm : 0U;
    status->r_rotate_min_z_cmm = axis == ARM_AXIS_R
        ? (uint16_t)(g_r_safe_z_mm * 100.0f + 0.5f) : 0U;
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
    arm_multi_item_t item = {*cmd, r_epoch};
    if (r_stop_pending || safety_is_estop()) return;
    (void)osMessageQueuePut(arm_multi_q, &item, 0U, 0U);
}

void arm_command(uint8_t op, uint8_t axis, int32_t target_0p01mm,
                 uint16_t speed_0p1mm_s, uint16_t accel_mm_s2)
{
    arm_cmd_item_t item;

    if (axis >= ARM_AXIS_COUNT)
        return;
    if (axis == ARM_AXIS_Z && op == ARM_CMD_STOP && motor_bus_z_cancel()) return;
    if (op == ARM_CMD_STOP) {
        uint32_t key = __get_PRIMASK();
        __disable_irq();
        r_stop_pending |= (uint8_t)(1U<<axis);
        ++r_epoch;
        __set_PRIMASK(key);
        (void)motor_bus_arm_cancel(g_cfg[axis].addr);
        return;
    }
    if (arm_cmd_q[axis] == NULL)
        return;
    item.r_epoch = r_epoch;
    if (r_stop_pending & (1U<<axis)) return;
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
    if (r_stop_pending) {
        uint32_t key = __get_PRIMASK();
        __disable_irq();
        uint8_t mask = r_stop_pending;
        r_stop_pending = 0U;
        __set_PRIMASK(key);
        for (i=0U; i<ARM_AXIS_COUNT; ++i)
            if ((mask & (1U<<i)) && !safety_is_estop()) arm_execute(ARM_CMD_STOP, i, 0);
    }
    if (safety_is_estop() != 0U)
    {
        ++r_epoch;
        uint8_t k;
        for (k = 0U; k < ARM_AXIS_COUNT; ++k)
        {
            if (g[k].state == ARM_STATE_MOVING || g[k].state == ARM_STATE_HOMING ||
                g[k].state == ARM_STATE_JOG || g[k].state == ARM_STATE_TRAVEL ||
                g[k].state == ARM_STATE_VEL)
            {
                if (k == ARM_AXIS_Z && zs.active) {
                    z_fault(Z_ABORTED);
                    continue;
                }
                arm_homing_abort_if_collision(k);
                arm_issue_stop(k);
                g[k].move_issued = 0U;
                g[k].vel_target_mm_s = 0.0f;
                g[k].vel_applied_mm_s = 0.0f;
                g[k].vel_last_rpm_x10 = 0;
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
        arm_multi_item_t multi;
        if (osMessageQueueGet(arm_multi_q, &multi, NULL, 0U) == osOK &&
            (multi.r_epoch == r_epoch))
            arm_run_multi(&multi.cmd);
    }


    for (i = 0U; i < ARM_AXIS_COUNT; ++i)
    {
        /* 先取队列里的下一条命令（每周期最多一条，保证顺序） */
        if (arm_cmd_q[i] != NULL)
        {
            arm_cmd_item_t item;
            if (osMessageQueueGet(arm_cmd_q[i], &item, NULL, 0U) == osOK &&
                (item.r_epoch == r_epoch))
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
