#include "chassis/chassis_kinematics.h"
#include "chassis/wheel_pid.h"
#include "cmsis_os.h"
#include "motor_bus/motor_bus_chassis.h"
#include "motor_bus/motor_bus_frames.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t now_ms;
static uint32_t velocity_frames, sync_frames, stop_calls;
static uint8_t estop, pending;
static HAL_StatusTypeDef result;

uint32_t HAL_GetTick(void) { return now_ms; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { }
void __set_PRIMASK(uint32_t mask) { (void)mask; }
uint8_t safety_is_estop(void) { return estop; }
void motor_bus_x42s_wake_task(void) { }

uint8_t motor_bus_x42s_start_chassis(const uint8_t *frame, uint16_t length,
                                    uint8_t require_ack,
                                    motor_bus_x42s_start_guard_t guard)
{
    assert(!pending);
    assert(frame != NULL && length >= 3U);
    if (guard && !guard()) return 0U;
    if (frame[1] == X42S_SYNC) {
        assert(frame[0] == 0U && !require_ack);
        ++sync_frames;
    } else if (frame[1] == X42S_VELOCITY) {
        assert(frame[7] == X42S_PRELOAD && !require_ack);
        ++velocity_frames;
    } else if (frame[1] == X42S_STOP) {
        assert(require_ack);
        ++stop_calls;
    }
    pending = 1U;
    return 1U;
}

static void complete_frame(void)
{
    assert(pending);
    pending = 0U;
    motor_bus_chassis_frame_done(result, now_ms);
}

static void reset_bus(void)
{
    now_ms = 1000U;
    velocity_frames = sync_frames = stop_calls = 0U;
    estop = pending = 0U;
    result = HAL_OK;
    motor_bus_chassis_init();
}

static void initialize_bus(void)
{
    reset_bus();
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT * 3U; ++i) {
        assert(!motor_bus_chassis_ready());
        assert(motor_bus_chassis_service(now_ms));
        complete_frame();
    }
    assert(motor_bus_chassis_ready() && motor_bus_chassis_stopped());
    stop_calls = 0U;
}

static void test_kinematics(void)
{
    int16_t wheel[4];
    assert(chassis_x_wheel_speed(&chassis_gains, 100.0f, 0.0f, 0.0f, wheel));
    assert(wheel[0] > 0 && wheel[1] < 0 && wheel[2] > 0 && wheel[3] > 0);
    assert(chassis_x_wheel_speed(&chassis_gains, 0.0f, 100.0f, 0.0f, wheel));
    assert(wheel[0] > 0 && wheel[1] > 0 && wheel[2] > 0 && wheel[3] < 0);
    assert(chassis_x_wheel_speed(&chassis_gains, 0.0f, 0.0f, 30.0f, wheel));
    assert(wheel[0] < 0 && wheel[1] < 0 && wheel[2] > 0 && wheel[3] < 0);
    assert(!chassis_x_wheel_speed(&chassis_gains, NAN, 0.0f, 0.0f, wheel));
}

static void test_pid_tracks_speed(void)
{
    wheel_pid_t pid;
    wheel_pid_init(&pid, CHASSIS_PID_KP, CHASSIS_PID_KI, CHASSIS_PID_KD,
                   CHASSIS_PID_INTEGRAL_LIMIT_RPM,
                   CHASSIS_PID_CORRECTION_LIMIT_RPM);
    float actual = 0.0f;
    float command = 0.0f;
    uint32_t t = 1000U;
    for (unsigned i = 0U; i < 150U; ++i) {
        command = wheel_pid_update(&pid, 60.0f, actual, t);
        actual += (command - actual) * 0.18f;
        t += 20U;
    }
    assert(fabsf(actual - 60.0f) < 1.0f);
    assert(fabsf(command - 60.0f) < CHASSIS_PID_CORRECTION_LIMIT_RPM + 1.0f);
}

static void test_motor_bus_stream(void)
{
    initialize_bus();
    const int16_t first[4] = {100, -100, 50, -50};
    motor_bus_chassis_set_velocity(first);
    now_ms += CHASSIS_WHEEL_UPDATE_MS;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT + 1U; ++i) {
        assert(motor_bus_chassis_service(now_ms));
        complete_frame();
    }
    assert(velocity_frames == 4U && sync_frames == 1U);
    assert(!motor_bus_chassis_stopped());
    now_ms += 500U;
    assert(!motor_bus_chassis_service(now_ms));
    assert(velocity_frames == 4U && sync_frames == 1U);

    estop = 1U;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        assert(motor_bus_chassis_service(now_ms));
        assert(!motor_bus_chassis_stopped());
        complete_frame();
    }
    assert(stop_calls == 4U && motor_bus_chassis_stopped());
    assert(!motor_bus_chassis_service(now_ms));
}

static void test_failed_preload_cannot_start_partially_loaded_group(void)
{
    initialize_bus();
    const int16_t target[4] = {80, 80, 80, 80};
    motor_bus_chassis_set_velocity(target);
    result = HAL_ERROR;
    for (unsigned i = 0U; i < 3U; ++i) {
        now_ms += CHASSIS_WHEEL_UPDATE_MS;
        assert(motor_bus_chassis_service(now_ms));
        complete_frame();
        assert(sync_frames == 0U);
    }
    assert(!motor_bus_chassis_ready() && motor_bus_chassis_fault());
    result = HAL_OK;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        assert(motor_bus_chassis_service(now_ms));
        complete_frame();
    }
    assert(stop_calls == 4U && motor_bus_chassis_stopped());
    assert(motor_bus_chassis_fault());
}

static void test_estop_never_initializes(void)
{
    reset_bus();
    estop = 1U;
    assert(!motor_bus_chassis_service(now_ms));
    assert(!motor_bus_chassis_ready());
}

int main(void)
{
    test_kinematics();
    test_pid_tracks_speed();
    test_motor_bus_stream();
    test_failed_preload_cannot_start_partially_loaded_group();
    test_estop_never_initializes();
    puts("PASS chassis wheel order, PID, sync gating and stop confirmation");
    return 0;
}
