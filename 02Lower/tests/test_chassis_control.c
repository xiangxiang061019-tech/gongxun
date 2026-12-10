#include "../APP/chassis/chassis_control.c"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t now_ms;
static uint8_t ready_state, stopped_state, fault_state, estop_state;
static int16_t actual_rpm_x10[CHASSIS_MOTOR_COUNT];
static uint32_t rpm_stamp[CHASSIS_MOTOR_COUNT];
static uint8_t rpm_valid[CHASSIS_MOTOR_COUNT];
static int16_t last_velocity[CHASSIS_MOTOR_COUNT];
static uint32_t set_velocity_calls, stop_calls, reinit_calls;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { }
void __set_PRIMASK(uint32_t mask) { (void)mask; }

uint8_t safety_is_estop(void) { return estop_state; }
uint8_t safety_get_flags(void) { return 0U; }
void safety_beat(uint8_t id) { (void)id; }
uint8_t arm_is_busy(void) { return 0U; }

void motor_bus_chassis_init(void)
{
    ready_state = stopped_state = fault_state = 0U;
    memset(last_velocity, 0, sizeof(last_velocity));
}
void motor_bus_chassis_set_velocity(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    ++set_velocity_calls;
    memcpy(last_velocity, rpm_x10, sizeof(last_velocity));
    stopped_state = 0U;
}
void motor_bus_chassis_stop(void)
{
    ++stop_calls;
    stopped_state = 1U;
}
void motor_bus_chassis_request_reinit(void)
{
    ++reinit_calls;
    ready_state = stopped_state = 0U;
}
uint8_t motor_bus_chassis_ready(void) { return ready_state; }
uint8_t motor_bus_chassis_stopped(void) { return stopped_state; }
uint8_t motor_bus_chassis_fault(void) { return fault_state; }
void motor_bus_cancel_move(void) { }

HAL_StatusTypeDef motor_bus_x42s_request_status(uint8_t address)
{
    (void)address;
    return HAL_OK;
}
uint8_t motor_bus_x42s_get_status_flags(uint8_t address, uint8_t *flags, uint32_t *age_ms)
{
    (void)address;
    (void)flags;
    (void)age_ms;
    return 0U;
}
uint8_t motor_bus_x42s_get_rpm(uint8_t address, int16_t *rpm_x10, uint32_t *stamp_ms)
{
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        if (motor_addresses[i] != address) continue;
        if (!rpm_valid[i]) return 0U;
        *rpm_x10 = actual_rpm_x10[i];
        *stamp_ms = rpm_stamp[i];
        return 1U;
    }
    return 0U;
}
void motor_bus_x42s_get_actual_rpm_x10(int16_t rpm_x10[4], uint16_t *valid_mask)
{
    memcpy(rpm_x10, actual_rpm_x10, sizeof(actual_rpm_x10));
    *valid_mask = 0x0FU;
}

void ops_link_get_pose(ops_pose_t *pose, uint32_t now)
{
    memset(pose, 0, sizeof(*pose));
    pose->valid = pose->ready = 1U;
    pose->last_pose_ms = now;
}
void ops_link_request_reset(void) { }

void rk_link_set_chassis_motion_allowed(uint8_t allowed) { (void)allowed; }
uint8_t rk_link_get_command(rk_velocity_command_t *command, uint32_t now)
{
    (void)command;
    (void)now;
    return 0U;
}

static void reset_controller(void)
{
    now_ms = 1000U;
    ready_state = stopped_state = 1U;
    fault_state = 0U;
    estop_state = 0U;
    set_velocity_calls = stop_calls = reinit_calls = 0U;
    memset(actual_rpm_x10, 0, sizeof(actual_rpm_x10));
    memset(rpm_stamp, 0, sizeof(rpm_stamp));
    memset(rpm_valid, 0, sizeof(rpm_valid));
    memset(last_velocity, 0, sizeof(last_velocity));
    chassis_init();
    ready_state = stopped_state = 1U;
    stop_calls = 0U;
}

static void test_target_ramp_and_pid(void)
{
    reset_controller();
    set_body_velocity(200.0f, 0.0f, 0.0f);
    int16_t first = target_rpm_x10[0];
    assert(first > 0 && first < 300);
    for (unsigned i = 0U; i < 20U; ++i)
        set_body_velocity(200.0f, 0.0f, 0.0f);
    int16_t final_target = target_rpm_x10[0];
    assert(final_target > first);

    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        actual_rpm_x10[i] = (int16_t)(target_rpm_x10[i] / 3);
        if (feedback_sign[i] < 0) actual_rpm_x10[i] = (int16_t)-actual_rpm_x10[i];
        rpm_stamp[i] = now_ms;
        rpm_valid[i] = 1U;
    }
    update_wheel_commands(now_ms, 1U);
    assert(command_rpm_x10[0] > target_rpm_x10[0]);

    now_ms += CHASSIS_PID_FEEDBACK_FRESH_MS + 1U;
    update_wheel_commands(now_ms, 1U);
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        assert(command_rpm_x10[i] == target_rpm_x10[i]);
    assert(stop_calls == 0U);
}

static void test_zero_target_ramps_down(void)
{
    reset_controller();
    set_body_velocity(200.0f, 0.0f, 0.0f);
    for (unsigned i = 0U; i < 10U; ++i)
        set_body_velocity(200.0f, 0.0f, 0.0f);
    assert(!all_zero(target_rpm_x10));
    set_body_velocity(0.0f, 0.0f, 0.0f);
    assert(!all_zero(target_rpm_x10));
    for (unsigned i = 0U; i < 20U; ++i)
        set_body_velocity(0.0f, 0.0f, 0.0f);
    assert(all_zero(target_rpm_x10));
}

static void test_explicit_stop(void)
{
    reset_controller();
    uint32_t before = stop_calls;
    chassis_post_stop(0U);
    assert(stop_calls == before + 1U);
    assert(stop_posted);
}

int main(void)
{
    test_target_ramp_and_pid();
    test_zero_target_ramps_down();
    test_explicit_stop();
    puts("PASS chassis target ramp, PID correction, stale-feedback hold and explicit stop");
    return 0;
}
