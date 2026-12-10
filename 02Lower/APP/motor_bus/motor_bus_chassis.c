#include "motor_bus/motor_bus_chassis.h"

#include "cmsis_os.h"
#include "config/config_app.h"
#include "FreeRTOS.h"
#include "motor_bus/motor_bus_frames.h"
#include "safety/safety_monitor.h"
#include "task.h"

#include <string.h>

static const uint8_t wheel_address[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0,
    CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2,
    CHASSIS_MOTOR_ADDR_3
};

static volatile int16_t requested_rpm_x10[CHASSIS_MOTOR_COUNT];
static int16_t sent_rpm_x10[CHASSIS_MOTOR_COUNT];
static volatile uint8_t move_active;
static volatile uint8_t stop_requested;
static volatile uint8_t reinit_requested;
static volatile uint8_t ready;
static volatile uint8_t stopped;
static volatile uint8_t faulted;
static uint8_t have_sent;
static uint32_t last_motion_ms;
static uint32_t last_init_ms;
static uint32_t last_stop_ms;

static void command_gap(void)
{
    uint32_t ticks = (MOTOR_BUS_X42S_SYNC_GAP_MS * osKernelGetTickFreq() + 999U) / 1000U;
    (void)osDelay(ticks + 1U);
}

static uint8_t all_zero(const int16_t values[CHASSIS_MOTOR_COUNT])
{
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        if (values[i] != 0) return 0U;
    }
    return 1U;
}

static HAL_StatusTypeDef send_preload(const uint8_t *frame, uint16_t length)
{
    HAL_StatusTypeDef status = HAL_ERROR;
    for (unsigned attempt = 0U; attempt < 2U; ++attempt) {
        if (safety_is_estop()) return HAL_BUSY;
        command_gap();
        status = motor_bus_x42s_send_control(frame, length, MOTOR_BUS_SEND_PRELOAD, NULL);
        safety_beat(SAFETY_BEAT_MOTOR_BUS);
        if (status == HAL_OK || status == HAL_TIMEOUT) return HAL_OK;
        if (status == HAL_BUSY) return status;
    }
    return status;
}

HAL_StatusTypeDef motor_bus_x42s_chassis_stop(uint8_t address)
{
    uint8_t frame[X42S_STOP_SIZE];
    motor_bus_stop_frame(frame, address, X42S_EXECUTE_NOW);
    return motor_bus_x42s_send_control_retry(frame, sizeof(frame));
}

static HAL_StatusTypeDef send_velocity_group(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    static const uint8_t sync[X42S_SYNC_SIZE] = {
        0U, X42S_SYNC, 0x66U, X42S_FRAME_END
    };

    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        int16_t rpm = rpm_x10[i];
        uint32_t magnitude = (uint32_t)(rpm < 0 ? -(int32_t)rpm : rpm);
        if (magnitude > CHASSIS_WHEEL_LIMIT_RPM * 10U) return HAL_ERROR;
    }

    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        uint8_t frame[X42S_VELOCITY_SIZE];
        int16_t rpm = rpm_x10[i];
        HAL_StatusTypeDef status;
        if (rpm == 0) {
            motor_bus_stop_frame(frame, wheel_address[i], X42S_PRELOAD);
            status = send_preload(frame, X42S_STOP_SIZE);
        } else {
            uint16_t magnitude = (uint16_t)(rpm < 0 ? -(int32_t)rpm : rpm);
            motor_bus_velocity_frame(frame, wheel_address[i], rpm < 0, magnitude,
                                     CHASSIS_WHEEL_RAMP_RPM_S, X42S_PRELOAD);
            status = send_preload(frame, X42S_VELOCITY_SIZE);
        }
        if (status != HAL_OK) return status;
    }

    command_gap();
    return motor_bus_x42s_send_control(sync, sizeof(sync), MOTOR_BUS_SEND_SYNC, NULL);
}

static uint8_t send_stop_group(void)
{
    uint8_t complete = 1U;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        if (safety_is_estop() ||
            motor_bus_x42s_chassis_stop(wheel_address[i]) != HAL_OK)
            complete = 0U;
        safety_beat(SAFETY_BEAT_MOTOR_BUS);
    }
    return complete;
}

void motor_bus_chassis_init(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    memset((void *)requested_rpm_x10, 0, sizeof(requested_rpm_x10));
    memset(sent_rpm_x10, 0, sizeof(sent_rpm_x10));
    move_active = 0U;
    stop_requested = 0U;
    reinit_requested = 1U;
    ready = 0U;
    stopped = 0U;
    faulted = 0U;
    have_sent = 0U;
    last_motion_ms = 0U;
    last_init_ms = 0U;
    last_stop_ms = 0U;
    __set_PRIMASK(irq);
}

void motor_bus_chassis_set_velocity(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    if (rpm_x10 == NULL) {
        motor_bus_chassis_stop();
        return;
    }
    if (all_zero(rpm_x10)) {
        motor_bus_chassis_stop();
        return;
    }
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    memcpy((void *)requested_rpm_x10, rpm_x10, sizeof(requested_rpm_x10));
    move_active = 1U;
    __set_PRIMASK(irq);
}

void motor_bus_chassis_stop(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (stopped && !move_active && !have_sent) {
        __set_PRIMASK(irq);
        return;
    }
    memset((void *)requested_rpm_x10, 0, sizeof(requested_rpm_x10));
    move_active = 0U;
    stop_requested = 1U;
    __set_PRIMASK(irq);
    motor_bus_x42s_wake_task();
}

void motor_bus_chassis_request_reinit(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    memset((void *)requested_rpm_x10, 0, sizeof(requested_rpm_x10));
    move_active = 0U;
    reinit_requested = 1U;
    stop_requested = 1U;
    ready = 0U;
    stopped = 0U;
    faulted = 0U;
    have_sent = 0U;
    __set_PRIMASK(irq);
    motor_bus_x42s_wake_task();
}

void motor_bus_cancel_move(void)
{
    motor_bus_chassis_stop();
}

uint8_t motor_bus_chassis_ready(void)
{
    return ready;
}

uint8_t motor_bus_chassis_stopped(void)
{
    return stopped;
}

uint8_t motor_bus_chassis_fault(void)
{
    return faulted;
}

uint8_t motor_bus_chassis_service(uint32_t now_ms)
{
    if (safety_is_estop()) {
        if (ready && !stop_requested) motor_bus_chassis_stop();
        if (!stop_requested) return 0U;
    }

    if (reinit_requested && !safety_is_estop() &&
        (uint32_t)(now_ms - last_init_ms) >= 200U) {
        last_init_ms = now_ms;
        if (motor_bus_x42s_init() == HAL_OK) {
            ready = 1U;
            stopped = 1U;
            faulted = 0U;
            reinit_requested = 0U;
            stop_requested = 0U;
        } else {
            ready = 0U;
            stopped = 0U;
            faulted = 1U;
        }
        return 1U;
    }

    if (stop_requested) {
        if ((uint32_t)(now_ms - last_stop_ms) < 40U) return 0U;
        last_stop_ms = now_ms;
        if (send_stop_group()) {
            stopped = 1U;
            stop_requested = 0U;
            move_active = 0U;
            have_sent = 0U;
            memset(sent_rpm_x10, 0, sizeof(sent_rpm_x10));
        }
        return 1U;
    }

    if (!ready || !move_active) return 0U;
    if (have_sent && memcmp(sent_rpm_x10, (const void *)requested_rpm_x10,
                            sizeof(sent_rpm_x10)) == 0)
        return 0U;
    if ((uint32_t)(now_ms - last_motion_ms) < CHASSIS_WHEEL_UPDATE_MS)
        return 0U;

    int16_t command[CHASSIS_MOTOR_COUNT];
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    memcpy(command, (const void *)requested_rpm_x10, sizeof(command));
    __set_PRIMASK(irq);

    HAL_StatusTypeDef status = send_velocity_group(command);
    last_motion_ms = now_ms;
    motor_bus_x42s_stats_t stats;
    motor_bus_x42s_get_stats(&stats);
    if (stats.faulted) {
        faulted = 1U;
        ready = 0U;
        stopped = 0U;
        motor_bus_chassis_stop();
    } else if (status == HAL_OK) {
        memcpy(sent_rpm_x10, command, sizeof(sent_rpm_x10));
        have_sent = 1U;
        stopped = 0U;
    }
    return 1U;
}
