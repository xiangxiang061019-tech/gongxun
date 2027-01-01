#include "motor_bus/motor_bus_chassis.h"

#include "config/config_app.h"
#include "motor_bus/motor_bus_frames.h"
#include "safety/safety_monitor.h"

#include <string.h>

static const uint8_t addresses[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
};

typedef enum { GROUP_IDLE, GROUP_INIT, GROUP_STOP, GROUP_VELOCITY } group_t;

/* ChassisTask owns the requested speeds. MotorBusTask owns the group snapshot. */
static volatile int16_t requested[CHASSIS_MOTOR_COUNT];
static volatile uint8_t stop_pending, init_pending, reset_pending;
static volatile uint8_t ready, stopped, faulted, settling;
static uint8_t quiet_wheels;
static uint32_t quiet_begin_ms;
static volatile group_t group;
static int16_t target[CHASSIS_MOTOR_COUNT], applied[CHASSIS_MOTOR_COUNT];
static uint8_t wheel, init_step, failed_stops, failed_groups;
static volatile uint8_t init_clear_protection;
static uint8_t init_first_step;
static uint32_t last_group_ms, stop_retry_at, init_retry_at;

/* Lock one published request to one group. One group per 10 ms control tick. */
static volatile uint32_t published, consumed, publish_ms;

static uint8_t all_zero(const int16_t speeds[CHASSIS_MOTOR_COUNT])
{
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        if (speeds[i] != 0) return 0U;
    return 1U;
}

void motor_bus_chassis_init(void)
{
    memset((void *)requested, 0, sizeof(requested));
    memset(applied, 0, sizeof(applied));
    consumed=published;
    ready = stopped = faulted = stop_pending = settling = quiet_wheels = 0U;
    reset_pending=0;
    init_pending = 1U;
    init_clear_protection = 1U;
    group = GROUP_IDLE;
    wheel = init_step = failed_stops = failed_groups = 0U;
    last_group_ms = stop_retry_at = init_retry_at = HAL_GetTick();
}

void motor_bus_chassis_set_velocity(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    if (rpm_x10 == NULL || all_zero(rpm_x10)) {
        motor_bus_chassis_stop();
        return;
    }
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    publish_ms=HAL_GetTick();
    ++published;
    memcpy((void *)requested, rpm_x10, sizeof(requested));
    __set_PRIMASK(irq);
    motor_bus_x42s_wake_task();
}

void motor_bus_chassis_sent(int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    memcpy(rpm_x10, applied, sizeof(applied));
    __set_PRIMASK(irq);
}

void motor_bus_chassis_stop(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    memset((void *)requested, 0, sizeof(requested));
    consumed=published;
    /* Software estop can arrive while boot initialization is still pending.
     * Stop unconditionally in that case, so SERVICE_RESET has real FE ACKs. */
    uint8_t wake = !stop_pending &&
        (group == GROUP_VELOCITY || ((ready || safety_is_estop()) && !stopped));
    if (wake) stop_pending = 1U;
    __set_PRIMASK(irq);
    if (wake) motor_bus_x42s_wake_task();
}

void motor_bus_chassis_request_reinit(void)
{
    motor_bus_chassis_stop();
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    ready = 0U;
    reset_pending = 1U;
    init_clear_protection = 1U;
    init_pending = 1U;
    __set_PRIMASK(irq);
    motor_bus_x42s_wake_task();
}

uint8_t motor_bus_chassis_ready(void) { return ready; }
uint8_t motor_bus_chassis_stopped(void) { return stopped; }
uint8_t motor_bus_chassis_fault(void) { return faulted; }
uint8_t motor_bus_chassis_initializing(void) { return group == GROUP_INIT; }
uint8_t motor_bus_chassis_group_active(void) { return group != GROUP_IDLE; }

uint8_t motor_bus_chassis_settling(void) { return settling; }

/* Only MotorBusTask writes this evidence. Start a new observation set after
 * all four direct FE ACKs, not from pre-braking samples. A recovery command
 * may clear software estop before queries restart, never this interlock. */
void motor_bus_chassis_observe_rpm(uint8_t i, uint16_t magnitude, uint32_t now)
{
    if (!settling || !stopped || i>=CHASSIS_MOTOR_COUNT) return;
    if (!quiet_wheels || now-quiet_begin_ms>60U) {
        quiet_wheels=0;
        quiet_begin_ms=now;
    }
    if (magnitude<=10U) quiet_wheels|=(uint8_t)(1U<<i); /* <=1 RPM */
    else quiet_wheels&=(uint8_t)~(1U<<i);
    if (quiet_wheels==((1U<<CHASSIS_MOTOR_COUNT)-1U)) settling=0U;
}

uint8_t motor_bus_chassis_moving(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    /* A reinit or a failed stop can clear ready before braking completes. */
    uint8_t moving = (group == GROUP_VELOCITY || (ready && !stopped) || stop_pending);
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        if (requested[i] != 0) moving = 1U;
    __set_PRIMASK(irq);
    return moving;
}

void motor_bus_chassis_transport_fault(void)
{
    uint8_t was_moving = motor_bus_chassis_moving();
    motor_bus_chassis_stop();
    ready = 0U;
    faulted = 1U;
    if (!safety_is_estop() && !was_moving) {
        init_pending = 1U;
        init_retry_at = HAL_GetTick() + 200U;
    }
    if (group != GROUP_STOP) group = GROUP_IDLE;
}

static uint8_t permit_velocity(void)
{
    return ready && !stop_pending && !init_pending && !safety_is_estop();
}

static uint8_t start_init_frame(void)
{
    uint8_t address = addresses[wheel];
    uint8_t frame[X42S_VELOCITY_SIZE];
    uint16_t length;
    switch (init_step) {
    case 0U: {
        const uint8_t clear[] = {address, 0x0EU, 0x52U, X42S_FRAME_END};
        memcpy(frame, clear, sizeof(clear));
        length = sizeof(clear);
        break;
    }
    case 1U:
        motor_bus_stop_frame(frame, address, X42S_EXECUTE_NOW);
        length = X42S_STOP_SIZE;
        break;
    case 2U: {
        const uint8_t mode[] = {address, X42S_SET_MODE, 0x69U, 0U,
                               MOTOR_BUS_X42S_CTRL_MODE, X42S_FRAME_END};
        memcpy(frame, mode, sizeof(mode));
        length = sizeof(mode);
        break;
    }
    default: {
        const uint8_t enable[] = {address, X42S_ENABLE, 0xABU, 1U,
                                 X42S_EXECUTE_NOW, X42S_FRAME_END};
        memcpy(frame, enable, sizeof(enable));
        length = sizeof(enable);
        break;
    }
    }
    return motor_bus_x42s_start_chassis(frame, length, init_step != 0U, NULL);
}

static uint8_t start_group_frame(void)
{
    uint8_t frame[X42S_VELOCITY_SIZE];
    if (group == GROUP_INIT) return start_init_frame();
    if (group == GROUP_STOP) {
        motor_bus_stop_frame(frame, addresses[wheel], X42S_EXECUTE_NOW);
        return motor_bus_x42s_start_chassis(frame, X42S_STOP_SIZE, 1U, NULL);
    }
    if (wheel == CHASSIS_MOTOR_COUNT) {
        const uint8_t sync[] = {0U, X42S_SYNC, 0x66U, X42S_FRAME_END};
        return motor_bus_x42s_start_chassis(sync, sizeof(sync), 0U, permit_velocity);
    }
    int16_t rpm = target[wheel];
    if (rpm == 0) {
        motor_bus_stop_frame(frame, addresses[wheel], X42S_PRELOAD);
        return motor_bus_x42s_start_chassis(frame, X42S_STOP_SIZE, 0U, permit_velocity);
    }
    uint16_t magnitude = (uint16_t)(rpm < 0 ? -(int32_t)rpm : rpm);
    motor_bus_velocity_frame(frame, addresses[wheel], rpm < 0, magnitude,
                             CHASSIS_WHEEL_RAMP_RPM_S, X42S_PRELOAD);
    return motor_bus_x42s_start_chassis(frame, X42S_VELOCITY_SIZE, 0U, permit_velocity);
}

uint8_t motor_bus_chassis_service(uint32_t now)
{
    /* The owner applies the reset only after the previous DMA completion.
     * Init sends a verified FE to every wheel before enabling it. */
    if (reset_pending && !safety_is_estop()) {
        uint32_t key=__get_PRIMASK();
        __disable_irq();
        reset_pending=failed_stops=failed_groups=stop_pending=ready=stopped=0;
        group=GROUP_IDLE;
        settling=1;
        quiet_wheels=0;
        consumed=published;
        init_pending=init_clear_protection=1;
        init_retry_at=stop_retry_at=now;
        __set_PRIMASK(key);
    }
    if (safety_is_estop()) {
        motor_bus_chassis_stop();
        if (group != GROUP_STOP) group = GROUP_IDLE;
    }
    if (stop_pending && group != GROUP_STOP) {
        group = GROUP_IDLE; /* Drop every unsent preload, including sync. */
        if ((int32_t)(now - stop_retry_at) < 0) return 0U;
        group = GROUP_STOP;
        wheel = failed_stops = 0U;
    }
    if (group == GROUP_IDLE && init_pending && !safety_is_estop() &&
        (int32_t)(now - init_retry_at) >= 0) {
        group = GROUP_INIT;
        init_first_step = init_clear_protection ? 0U : 1U;
        init_step = init_first_step;
        wheel = 0U;
    }
    if (group == GROUP_IDLE && ready && !safety_is_estop() &&
        published!=consumed && (stopped || (uint32_t)(now-last_group_ms)>=CHASSIS_WHEEL_UPDATE_MS)) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        memcpy(target, (const void *)requested, sizeof(target));
        consumed=published;
        if (!stop_pending && !init_pending && !all_zero(target)) {
            group = GROUP_VELOCITY;
            if (!stopped && (uint32_t)(now-last_group_ms)<2U*CHASSIS_WHEEL_UPDATE_MS)
                last_group_ms+=CHASSIS_WHEEL_UPDATE_MS;
            else last_group_ms=publish_ms;
            stopped = 0U;
            wheel = 0U;
        }
        __set_PRIMASK(irq);
    }
    if (group == GROUP_IDLE) return 0U;

    /* A quiet address has not acquired the UART. Leave the wheel and
     * group cursor intact while unrelated feedback uses the gap. */
    return start_group_frame();
}

void motor_bus_chassis_frame_done(HAL_StatusTypeDef result, uint32_t now)
{
    switch (group) {
    case GROUP_STOP:
        if (result != HAL_OK) ++failed_stops;
        if (++wheel == CHASSIS_MOTOR_COUNT) {
            uint32_t irq = __get_PRIMASK();
            __disable_irq();
            if (failed_stops == 0U) {
                settling = 1U;
                quiet_wheels = 0U;
                stopped = 1U;
                stop_pending = 0U;
                memset(applied, 0, sizeof(applied));
            } else {
                stopped = ready = 0U;
                faulted = 1U;
                stop_retry_at = now + 40U;
            }
            group = GROUP_IDLE;
            __set_PRIMASK(irq);
        }
        break;
    case GROUP_INIT:
        if (result != HAL_OK || safety_is_estop()) {
            ready = 0U;
            if (result != HAL_OK) faulted = 1U;
            init_retry_at = now + 200U;
            group = GROUP_IDLE;
        } else if (++init_step == 4U) {
            init_step = init_first_step;
            if (++wheel == CHASSIS_MOTOR_COUNT) {
                uint32_t irq = __get_PRIMASK();
                __disable_irq();
                init_pending = stop_pending = init_clear_protection = 0U;
                faulted = failed_groups = 0U;
                for (unsigned i=0;i<4U;++i) motor_bus_x42s_invalidate_status(addresses[i]);
                ready = stopped = 1U;
                memset(applied, 0, sizeof(applied));
                group = GROUP_IDLE;
                __set_PRIMASK(irq);
            }
        }
        break;
    case GROUP_VELOCITY:
        if (stop_pending || init_pending || safety_is_estop()) {
            group = GROUP_IDLE;
        } else if (result != HAL_OK) {
            if (++failed_groups >= 3U) {
                stop_pending = faulted = 1U;
                ready = 0U;
            }
            group = GROUP_IDLE;
        } else if (wheel == CHASSIS_MOTOR_COUNT) {
            uint32_t irq = __get_PRIMASK();
            __disable_irq();
            memcpy(applied, target, sizeof(applied));
            __set_PRIMASK(irq);
            failed_groups = 0U;
            group = GROUP_IDLE;
        } else {
            ++wheel;
        }
        break;
    default:
        break;
    }
}
