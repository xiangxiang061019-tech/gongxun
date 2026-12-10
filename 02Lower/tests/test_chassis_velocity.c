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
static uint32_t init_calls, velocity_frames, sync_frames, stop_calls;
static HAL_StatusTypeDef init_result;
static HAL_StatusTypeDef send_result;
static uint8_t estop;
static uint8_t transport_fault;
static uint8_t last_direction;
static uint16_t last_speed_x10;

uint32_t HAL_GetTick(void) { return now_ms; }
int osDelay(uint32_t ticks) { now_ms += ticks; return osOK; }
uint32_t __get_PRIMASK(void) { return 0U; }
void __disable_irq(void) { }
void __set_PRIMASK(uint32_t mask) { (void)mask; }

uint8_t safety_is_estop(void) { return estop; }
void safety_beat(uint8_t id) { (void)id; }
void motor_bus_x42s_wake_task(void) { }

void motor_bus_x42s_get_stats(motor_bus_x42s_stats_t *stats)
{
    memset(stats, 0, sizeof(*stats));
    stats->faulted = transport_fault;
}

HAL_StatusTypeDef motor_bus_x42s_init(void)
{
    ++init_calls;
    return init_result;
}

HAL_StatusTypeDef motor_bus_x42s_send_control(const uint8_t *frame, uint16_t length,
                                              motor_bus_send_kind_t kind,
                                              motor_bus_x42s_start_guard_t guard)
{
    (void)guard;
    assert(frame != NULL);
    assert(length >= 3U);
    if (kind == MOTOR_BUS_SEND_SYNC) {
        assert(frame[0] == 0U && frame[1] == X42S_SYNC);
        ++sync_frames;
    } else if (frame[1] == X42S_VELOCITY) {
        ++velocity_frames;
        last_direction = frame[2];
        last_speed_x10 = (uint16_t)(((uint16_t)frame[5] << 8U) | frame[6]);
    }
    return send_result;
}

HAL_StatusTypeDef motor_bus_x42s_send_control_retry(const uint8_t *frame, uint16_t length)
{
    assert(frame != NULL && length >= 3U);
    if (frame[1] == X42S_STOP) ++stop_calls;
    return HAL_OK;
}

static void reset_bus(void)
{
    now_ms = 1000U;
    init_calls = velocity_frames = sync_frames = stop_calls = 0U;
    init_result = HAL_OK;
    send_result = HAL_OK;
    estop = 0U;
    transport_fault = 0U;
    last_direction = 0xFFU;
    last_speed_x10 = 0U;
    motor_bus_chassis_init();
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
    reset_bus();
    assert(!motor_bus_chassis_ready());
    assert(motor_bus_chassis_service(now_ms));
    assert(init_calls == 1U && motor_bus_chassis_ready());
    assert(motor_bus_chassis_stopped());

    const int16_t first[4] = {100, -100, 50, -50};
    motor_bus_chassis_set_velocity(first);
    now_ms += CHASSIS_WHEEL_UPDATE_MS;
    assert(motor_bus_chassis_service(now_ms));
    assert(velocity_frames == 4U && sync_frames == 1U);
    assert(!motor_bus_chassis_stopped());

    now_ms += 500U;
    assert(!motor_bus_chassis_service(now_ms));
    assert(velocity_frames == 4U && sync_frames == 1U);

    const int16_t second[4] = {120, -120, 60, -60};
    motor_bus_chassis_set_velocity(second);
    now_ms += CHASSIS_WHEEL_UPDATE_MS;
    assert(motor_bus_chassis_service(now_ms));
    assert(velocity_frames == 8U && sync_frames == 2U);

    motor_bus_chassis_stop();
    now_ms += CHASSIS_WHEEL_UPDATE_MS;
    assert(motor_bus_chassis_service(now_ms));
    assert(stop_calls == 4U && motor_bus_chassis_stopped());

    now_ms += 500U;
    assert(!motor_bus_chassis_service(now_ms));
    assert(stop_calls == 4U);
    motor_bus_chassis_stop();
    now_ms += 100U;
    assert(!motor_bus_chassis_service(now_ms));
    assert(stop_calls == 4U);
}

static void test_missing_preload_ack_is_not_fatal(void)
{
    reset_bus();
    assert(motor_bus_chassis_service(now_ms));
    const int16_t target[4] = {80, 80, 80, 80};
    motor_bus_chassis_set_velocity(target);
    now_ms += CHASSIS_WHEEL_UPDATE_MS;
    send_result = HAL_TIMEOUT;
    assert(motor_bus_chassis_service(now_ms));
    assert(motor_bus_chassis_ready());
    assert(!motor_bus_chassis_fault());
}

static void test_transient_send_errors_do_not_latch_motion(void)
{
    reset_bus();
    assert(motor_bus_chassis_service(now_ms));
    const int16_t target[4] = {90, 90, 90, 90};
    motor_bus_chassis_set_velocity(target);
    send_result = HAL_ERROR;
    for (unsigned i = 0U; i < 5U; ++i) {
        now_ms += CHASSIS_WHEEL_UPDATE_MS;
        assert(motor_bus_chassis_service(now_ms));
    }
    assert(motor_bus_chassis_ready());
    assert(!motor_bus_chassis_fault());
}

static void test_estop_never_initializes(void)
{
    reset_bus();
    estop = 1U;
    assert(!motor_bus_chassis_service(now_ms));
    assert(init_calls == 0U);
    assert(!motor_bus_chassis_ready());
}

int main(void)
{
    test_kinematics();
    test_pid_tracks_speed();
    test_motor_bus_stream();
    test_missing_preload_ack_is_not_fatal();
    test_transient_send_errors_do_not_latch_motion();
    test_estop_never_initializes();
    puts("PASS clean PID wheel-speed control, unchanged-command hold, stop priority and optional ACK");
    return 0;
}
