#include "chassis/chassis_control.h"

#include "arm/arm_control.h"
#include "chassis/chassis_kinematics.h"
#include "chassis/wheel_pid.h"
#include "cmsis_os.h"
#include "config/config_app.h"
#include "FreeRTOS.h"
#include "motor_bus/motor_bus_chassis.h"
#include "ops/ops_link.h"
#include "rk/rk_link.h"
#include "rk/rk_protocol.h"
#include "safety/safety_monitor.h"
#include "system/system_timing.h"
#include "task.h"

#include <math.h>
#include <string.h>

static const uint8_t motor_addresses[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
};
static const int8_t feedback_sign[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_FEEDBACK_SIGN_0, CHASSIS_FEEDBACK_SIGN_1,
    CHASSIS_FEEDBACK_SIGN_2, CHASSIS_FEEDBACK_SIGN_3
};

static wheel_pid_t wheel_pid[CHASSIS_MOTOR_COUNT];
static int16_t target_rpm_x10[CHASSIS_MOTOR_COUNT];
static int16_t command_rpm_x10[CHASSIS_MOTOR_COUNT];
static int16_t applied_rpm[CHASSIS_MOTOR_COUNT];
static float correction_rpm[CHASSIS_MOTOR_COUNT];
static uint32_t feedback_stamp[CHASSIS_MOTOR_COUNT];
static uint8_t status_flags[CHASSIS_MOTOR_COUNT];

static volatile uint8_t stop_posted;
static volatile uint8_t emergency_posted;
static volatile uint8_t reinit_posted;
static volatile uint8_t debug_kind;
static volatile uint8_t debug_wheel;
static volatile int16_t debug_rpm;
static uint32_t debug_deadline_ms;

static uint8_t motor_ready_last;
static uint8_t safe_stopped;
static uint8_t motion_fault;
static volatile uint8_t motion_fault_source;
static volatile uint8_t motion_fault_wheel;
static volatile uint8_t motion_fault_flags;
static volatile uint8_t status_seen_mask;
static volatile uint8_t status_disabled_mask;
static volatile uint8_t status_special_mask;

static rk_chassis_status_t chassis_status;
static volatile uint16_t loop_period_last_ms;
static volatile uint16_t loop_period_max_ms;
static volatile uint32_t loop_max_us;
static volatile uint32_t loop_missed_releases;

static uint8_t all_zero(const int16_t values[CHASSIS_MOTOR_COUNT])
{
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        if (values[i] != 0) return 0U;
    }
    return 1U;
}

static void set_motion_fault(uint8_t source, uint8_t wheel, uint8_t flags)
{
    if (!motion_fault) {
        motion_fault_source = source;
        motion_fault_wheel = wheel;
        motion_fault_flags = flags;
    }
    motion_fault = 1U;
    motor_bus_chassis_request_reinit();
}

static void stop_all(void)
{
    memset(target_rpm_x10, 0, sizeof(target_rpm_x10));
    memset(command_rpm_x10, 0, sizeof(command_rpm_x10));
    memset(applied_rpm, 0, sizeof(applied_rpm));
    memset(correction_rpm, 0, sizeof(correction_rpm));
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        wheel_pid_reset(&wheel_pid[i]);
    motor_bus_chassis_stop();
}

static void set_body_velocity(float vx, float vy, float yaw_deg_s)
{
    int16_t raw[CHASSIS_MOTOR_COUNT] = {0};
    if (!chassis_x_wheel_speed(&chassis_gains, vx, vy, yaw_deg_s, raw)) {
        stop_all();
        return;
    }

    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        int32_t delta = (int32_t)raw[i] - target_rpm_x10[i];
        if (delta > (int32_t)CHASSIS_WHEEL_COMMAND_STEP_X10)
            delta = CHASSIS_WHEEL_COMMAND_STEP_X10;
        else if (delta < -(int32_t)CHASSIS_WHEEL_COMMAND_STEP_X10)
            delta = -(int32_t)CHASSIS_WHEEL_COMMAND_STEP_X10;
        int16_t next = (int16_t)(target_rpm_x10[i] + delta);
        if ((target_rpm_x10[i] > 0 && next < 0) ||
            (target_rpm_x10[i] < 0 && next > 0))
            wheel_pid_reset(&wheel_pid[i]);
        target_rpm_x10[i] = next;
    }
}

static void update_wheel_commands(uint32_t now, uint8_t feedback_allowed)
{
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        int16_t actual_x10 = 0;
        uint32_t stamp = 0U;
        uint8_t fresh = feedback_allowed &&
            motor_bus_x42s_get_rpm(motor_addresses[i], &actual_x10, &stamp) &&
            (uint32_t)(now - stamp) <= CHASSIS_PID_FEEDBACK_FRESH_MS;

        if (!fresh) {
            correction_rpm[i] *= 0.85f;
            command_rpm_x10[i] = target_rpm_x10[i];
            wheel_pid_reset(&wheel_pid[i]);
            continue;
        }

        if (feedback_sign[i] < 0) actual_x10 = (int16_t)-actual_x10;
        if (stamp != feedback_stamp[i]) {
            feedback_stamp[i] = stamp;
            float target_rpm = (float)target_rpm_x10[i] * 0.1f;
            float measured_rpm = (float)actual_x10 * 0.1f;
            float command_rpm = wheel_pid_update(
                &wheel_pid[i], target_rpm, measured_rpm, now
            );
            correction_rpm[i] = command_rpm - target_rpm;
            int32_t command_x10 = (int32_t)lroundf(command_rpm * 10.0f);
            int32_t limit = CHASSIS_WHEEL_LIMIT_RPM * 10;
            if (command_x10 > limit) command_x10 = limit;
            if (command_x10 < -limit) command_x10 = -limit;
            command_rpm_x10[i] = (int16_t)command_x10;
        } else {
            float command_rpm = (float)target_rpm_x10[i] * 0.1f + correction_rpm[i];
            int32_t command_x10 = (int32_t)lroundf(command_rpm * 10.0f);
            int32_t limit = CHASSIS_WHEEL_LIMIT_RPM * 10;
            if (command_x10 > limit) command_x10 = limit;
            if (command_x10 < -limit) command_x10 = -limit;
            command_rpm_x10[i] = (int16_t)command_x10;
        }
    }
}

static void monitor_drive_status(uint32_t now)
{
    static uint32_t next_request_ms;
    static uint8_t request_index;

    if ((int32_t)(now - next_request_ms) >= 0) {
        (void)motor_bus_x42s_request_status(motor_addresses[request_index]);
        request_index = (uint8_t)((request_index + 1U) % CHASSIS_MOTOR_COUNT);
        next_request_ms = now + CHASSIS_STATUS_POLL_MS;
    }

    uint8_t seen = 0U, disabled = 0U, special = 0U;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        uint8_t flags = 0U;
        uint32_t age = 0U;
        if (!motor_bus_x42s_get_status_flags(motor_addresses[i], &flags, &age) ||
            age > CHASSIS_PID_FEEDBACK_FRESH_MS)
            continue;

        status_flags[i] = flags;
        seen |= (uint8_t)(1U << i);
        if (!(flags & 0x01U)) disabled |= (uint8_t)(1U << i);
        if (flags & 0x0CU) special |= (uint8_t)(1U << i);
    }
    status_seen_mask = seen;
    status_disabled_mask = disabled;
    status_special_mask = special;
}

void chassis_request_wheel_debug(uint8_t wheel, int16_t rpm)
{
    if (rpm != 0 && (!motor_bus_chassis_ready() || !motor_bus_chassis_stopped()))
        return;
    if (rpm == 0) {
        chassis_post_stop(0U);
        return;
    }
    debug_wheel = wheel;
    debug_rpm = rpm;
    debug_kind = wheel < CHASSIS_MOTOR_COUNT ? 1U : 0U;
}

void chassis_request_all_wheels_debug(int16_t rpm)
{
    if (rpm != 0 && (!motor_bus_chassis_ready() || !motor_bus_chassis_stopped()))
        return;
    if (rpm == 0) {
        chassis_post_stop(0U);
        return;
    }
    debug_rpm = rpm;
    debug_kind = 2U;
}

void chassis_request_motor_reinit(void)
{
    reinit_posted = 1U;
    chassis_post_stop(0U);
}

uint8_t chassis_request_service_reset(void)
{
    if (!motor_bus_chassis_stopped() || safety_is_estop() || arm_is_busy())
        return 0U;
    ops_link_request_reset();
    chassis_request_motor_reinit();
    return 1U;
}

void chassis_post_stop(uint8_t emergency)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    stop_posted = 1U;
    emergency_posted |= emergency;
    __set_PRIMASK(irq);
    motor_bus_chassis_stop();
}

void chassis_init(void)
{
    motor_bus_chassis_init();
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        wheel_pid_init(&wheel_pid[i], CHASSIS_PID_KP, CHASSIS_PID_KI, CHASSIS_PID_KD,
                       CHASSIS_PID_INTEGRAL_LIMIT_RPM,
                       CHASSIS_PID_CORRECTION_LIMIT_RPM);
    }
    memset(target_rpm_x10, 0, sizeof(target_rpm_x10));
    memset(command_rpm_x10, 0, sizeof(command_rpm_x10));
    memset(applied_rpm, 0, sizeof(applied_rpm));
    memset(correction_rpm, 0, sizeof(correction_rpm));
    memset(feedback_stamp, 0, sizeof(feedback_stamp));
    stop_posted = 0U;
    emergency_posted = 0U;
    reinit_posted = 0U;
    debug_kind = 0U;
    motor_ready_last = 0U;
    safe_stopped = 0U;
    motion_fault = 0U;
    motion_fault_source = CHASSIS_FAULT_NONE;
    motion_fault_wheel = 0xFFU;
    motion_fault_flags = 0U;
    memset(&chassis_status, 0, sizeof(chassis_status));
    rk_link_set_chassis_motion_allowed(0U);
}

uint8_t chassis_is_safe_stopped(void)
{
    return safe_stopped;
}

void chassis_read_status(rk_chassis_status_t *status)
{
    if (status == NULL) return;
    taskENTER_CRITICAL();
    *status = chassis_status;
    taskEXIT_CRITICAL();
}

uint16_t chassis_get_loop_period_max_ms(void)
{
    return loop_period_max_ms;
}

uint16_t chassis_get_loop_period_last_ms(void)
{
    return loop_period_last_ms;
}

void chassis_read_timing(uint32_t *max_us, uint32_t *misses)
{
    if (max_us != NULL) *max_us = loop_max_us;
    if (misses != NULL) *misses = loop_missed_releases;
}

void chassis_get_motor_fault_diag(uint8_t *source, uint8_t *wheel, uint8_t *flags,
                                  uint8_t statuses[4], uint8_t *seen_mask,
                                  uint8_t *disabled_mask, uint8_t *special_mask)
{
    if (source != NULL) *source = motion_fault_source;
    if (wheel != NULL) *wheel = motion_fault_wheel;
    if (flags != NULL) *flags = motion_fault_flags;
    if (statuses != NULL) memcpy(statuses, status_flags, sizeof(status_flags));
    if (seen_mask != NULL) *seen_mask = status_seen_mask;
    if (disabled_mask != NULL) *disabled_mask = status_disabled_mask;
    if (special_mask != NULL) *special_mask = status_special_mask;
}

void chassis_task(void *argument)
{
    (void)argument;
    uint32_t next_tick = osKernelGetTickCount();

    for (;;) {
        uint32_t now = HAL_GetTick();
#ifdef DWT
        uint32_t cycles = DWT->CYCCNT;
#endif
        uint8_t stop_event, emergency_event;
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        stop_event = stop_posted;
        emergency_event = emergency_posted;
        stop_posted = 0U;
        emergency_posted = 0U;
        if (reinit_posted) {
            motor_bus_chassis_request_reinit();
            reinit_posted = 0U;
        }
        __set_PRIMASK(irq);

        safety_beat(SAFETY_BEAT_CHASSIS);
        uint8_t ready = motor_bus_chassis_ready();
        if (ready != motor_ready_last) {
            rk_link_set_chassis_motion_allowed(ready);
            motor_ready_last = ready;
        }
        uint8_t module_fault = motor_bus_chassis_fault();
        if (ready && !module_fault && motion_fault) {
            motion_fault = 0U;
            motion_fault_source = CHASSIS_FAULT_NONE;
            motion_fault_wheel = 0xFFU;
            motion_fault_flags = 0U;
        } else if (module_fault) {
            set_motion_fault(CHASSIS_FAULT_MOTION_JOB, 0xFFU, 0U);
        } else if (motion_fault) {
            motor_bus_chassis_stop();
        }

        safe_stopped = motor_bus_chassis_stopped();
        if (safety_is_estop() || emergency_event) {
            debug_kind = 0U;
            stop_all();
            safe_stopped = motor_bus_chassis_stopped();
        } else if (stop_event) {
            debug_kind = 0U;
            stop_all();
            safe_stopped = motor_bus_chassis_stopped();
        }

        ops_pose_t pose;
        ops_link_get_pose(&pose, now);

        uint8_t moving = 0U;
        uint8_t link_alive = 0U;
        if (ready && !motion_fault && !safety_is_estop() && !stop_event && !emergency_event) {
            rk_velocity_command_t velocity = {0};
            uint8_t command_valid = rk_link_get_command(&velocity, now);
            link_alive = command_valid;
            if (debug_kind != 0U) {
                if (motor_bus_chassis_stopped()) debug_deadline_ms = now + CHASSIS_DEBUG_IDLE_MS;
                if ((int32_t)(now - debug_deadline_ms) >= 0) {
                    debug_kind = 0U;
                    stop_all();
                } else {
                    memset(target_rpm_x10, 0, sizeof(target_rpm_x10));
                    if (debug_kind == 2U) {
                        for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
                            target_rpm_x10[i] = (int16_t)(debug_rpm * 10);
                    } else if (debug_wheel < CHASSIS_MOTOR_COUNT) {
                        target_rpm_x10[debug_wheel] = (int16_t)(debug_rpm * 10);
                    }
                    moving = !all_zero(target_rpm_x10);
                }
            } else if (command_valid && !velocity.emergency_stop) {
                set_body_velocity((float)velocity.vx_mm_s,
                                  (float)velocity.vy_mm_s,
                                  (float)velocity.yaw_mdeg_s * 0.001f);
                moving = !all_zero(target_rpm_x10);
            } else {
                stop_all();
            }

            update_wheel_commands(now, moving);
            if (moving) {
                motor_bus_chassis_set_velocity(command_rpm_x10);
                for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
                    applied_rpm[i] = (int16_t)lroundf((float)command_rpm_x10[i] * 0.1f);
            } else if (target_rpm_x10[0] == 0 && target_rpm_x10[1] == 0 &&
                       target_rpm_x10[2] == 0 && target_rpm_x10[3] == 0) {
                motor_bus_chassis_stop();
            }
        } else {
            stop_all();
        }
        safe_stopped = motor_bus_chassis_stopped();
        monitor_drive_status(now);

        int16_t actual_rpm_x10[CHASSIS_MOTOR_COUNT] = {0};
        uint16_t actual_mask = 0U;
        motor_bus_x42s_get_actual_rpm_x10(actual_rpm_x10, &actual_mask);
        for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
            if (feedback_sign[i] < 0) actual_rpm_x10[i] = (int16_t)-actual_rpm_x10[i];
        }

        rk_chassis_status_t status = {0};
        status.uptime_ms = now;
        status.x_mm = (int32_t)(pose.valid ? pose.x_mm : 0.0f);
        status.y_mm = (int32_t)(pose.valid ? pose.y_mm : 0.0f);
        status.yaw_mdeg = (int32_t)((pose.valid ? pose.yaw_deg : 0.0f) * 1000.0f);
        status.ops_flags = (pose.valid ? 1U : 0U) | (pose.ready ? 2U : 0U);
        status.actual_valid_mask = actual_mask;
        memcpy(status.actual_rpm_x10, actual_rpm_x10, sizeof(actual_rpm_x10));
        for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
            status.wheel_rpm[i] = applied_rpm[i];
        if (ready) status.flags |= RK_STATUS_FLAG_MOTOR_READY;
        if (safe_stopped) status.flags |= RK_STATUS_FLAG_SAFE_STOPPED;
        if (pose.valid) status.flags |= RK_STATUS_FLAG_OPS_VALID;
        if (link_alive) status.flags |= RK_STATUS_FLAG_LINK_ALIVE;
        if (moving) status.flags |= RK_STATUS_FLAG_ENABLED;
        if (emergency_event || safety_is_estop()) status.flags |= RK_STATUS_FLAG_EMERGENCY_STOP;
        status.safety_flags = safety_get_flags() |
            ((motion_fault || module_fault) ? SAFETY_FLAG_MOTOR_FAULT : 0U);
        taskENTER_CRITICAL();
        chassis_status = status;
        taskEXIT_CRITICAL();

#ifdef DWT
        uint32_t elapsed_us = (DWT->CYCCNT - cycles) / (SystemCoreClock / 1000000U);
        if (elapsed_us > loop_max_us) loop_max_us = elapsed_us;
#endif
        static uint32_t last_loop_ms;
        uint16_t period = last_loop_ms == 0U ? 0U : (uint16_t)(now - last_loop_ms);
        last_loop_ms = now;
        loop_period_last_ms = period;
        if (period > loop_period_max_ms) loop_period_max_ms = period;
        loop_missed_releases += system_wait_period(&next_tick, CHASSIS_TASK_PERIOD_MS);
    }
}
