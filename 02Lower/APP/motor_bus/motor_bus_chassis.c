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
static volatile uint8_t stop_pending, init_pending;
static volatile uint8_t ready, stopped, faulted;
static volatile group_t group;
static int16_t target[CHASSIS_MOTOR_COUNT], applied[CHASSIS_MOTOR_COUNT];
static uint8_t wheel, init_step, failed_stops, failed_groups;
static volatile uint8_t init_clear_protection;
static uint8_t init_first_step;
static uint32_t last_group_ms, stop_retry_at, init_retry_at;

/* The controller publishes every 20 ms. A 30 ms group otherwise alternates
 * one and two controller intervals. Re-time only the longitudinal component
 * at capture, about the centre of the sample interval. Correct by at most
 * a quarter tick. Do not re-time steering, lateral motion or a stopped wheel. */
typedef struct {
    int32_t sum, delta;
    uint32_t stamp, period;
    uint8_t valid;
} travel_phase_t;

static const int8_t drive_sign[4] = {
    CHASSIS_DIR_SIGN_0, CHASSIS_DIR_SIGN_1, CHASSIS_DIR_SIGN_2, CHASSIS_DIR_SIGN_3
};

static void travel_update(travel_phase_t *s, const int16_t rpm[4], uint32_t now, uint8_t travel)
{
    int32_t sum=0;
    for (unsigned i=0; i<4; i++) {
        int32_t value=(int32_t)rpm[i]*drive_sign[i];
        if (value*rpm[0]<=0) travel=0;
        sum+=value;
    }
    s->period=now-s->stamp;
    s->delta=(travel && s->valid && s->period>=18U && s->period<=22U &&
              (sum>0)==(s->sum>0)) ? sum-s->sum : 0;
    s->sum=sum;
    s->stamp=now;
    s->valid=travel;
}

static void travel_capture(const travel_phase_t *s, int16_t rpm[4], uint32_t now)
{
    uint32_t age=now-s->stamp;
    if (!s->valid || !s->delta || age>=CHASSIS_TASK_PERIOD_MS) return;
    int32_t offset=(int32_t)age-(int32_t)CHASSIS_TASK_PERIOD_MS/2;
    if (offset>5) offset=5;
    if (offset< -5) offset=-5;
    int32_t divisor=4*(int32_t)s->period;
    int32_t num=s->delta*offset;
    int32_t dx=(num+(num<0 ? -divisor/2 : divisor/2))/divisor;
    if (!dx || dx>27 || dx< -27) return;
    for (unsigned i=0; i<4; i++) {
        int32_t next=rpm[i]+drive_sign[i]*dx;
        if (next*rpm[i]<=0 || next>2750 || next< -2750) return;
    }
    for (unsigned i=0; i<4; i++) rpm[i]=(int16_t)(rpm[i]+drive_sign[i]*dx);
}

static travel_phase_t travel_phase;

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
    travel_phase.valid=0;
    ready = stopped = faulted = stop_pending = 0U;
    init_pending = 1U;
    init_clear_protection = 0U;
    group = GROUP_IDLE;
    wheel = init_step = failed_stops = failed_groups = 0U;
    last_group_ms = stop_retry_at = init_retry_at = HAL_GetTick();
}

static void publish_velocity(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT], uint8_t travel)
{
    if (rpm_x10 == NULL || all_zero(rpm_x10)) {
        motor_bus_chassis_stop();
        return;
    }
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    travel_update(&travel_phase,rpm_x10,HAL_GetTick(),travel);
    memcpy((void *)requested, rpm_x10, sizeof(requested));
    __set_PRIMASK(irq);
    motor_bus_x42s_wake_task();
}

void motor_bus_chassis_set_velocity(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    publish_velocity(rpm_x10,0U);
}

void motor_bus_chassis_set_travel(const int16_t rpm_x10[CHASSIS_MOTOR_COUNT])
{
    publish_velocity(rpm_x10,1U);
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
    travel_phase.valid=0;
    uint8_t wake = !stop_pending &&
        (group == GROUP_VELOCITY || (ready && !stopped));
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
    init_clear_protection = 1U;
    init_pending = 1U;
    __set_PRIMASK(irq);
    motor_bus_x42s_wake_task();
}

void motor_bus_cancel_move(void) { motor_bus_chassis_stop(); }
uint8_t motor_bus_chassis_ready(void) { return ready; }
uint8_t motor_bus_chassis_stopped(void) { return stopped; }
uint8_t motor_bus_chassis_fault(void) { return faulted; }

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
    motor_bus_chassis_stop();
    ready = 0U;
    faulted = 1U;
    if (group != GROUP_STOP) group = GROUP_IDLE;
}

static uint8_t permit_velocity(void)
{
    return ready && !stop_pending && !init_pending;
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
        (uint32_t)(now - last_group_ms) >= CHASSIS_WHEEL_UPDATE_MS) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        memcpy(target, (const void *)requested, sizeof(target));
        travel_capture(&travel_phase,target,now);
        if (!stop_pending && !init_pending && !all_zero(target) &&
            memcmp(applied, target, sizeof(target)) != 0) {
            group = GROUP_VELOCITY;
            stopped = 0U;
            last_group_ms = now;
            wheel = 0U;
        }
        __set_PRIMASK(irq);
    }
    if (group == GROUP_IDLE) return 0U;

    /* While a group is in progress, only its frames use USART3. */
    (void)start_group_frame();
    return 1U;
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
