/* Run the actual RK RX/TX wire code and the one navigation executor on a PC. */
#include "main.h"
#include "config/config_app.h"
#include "cmsis_os.h"
#include "chassis/chassis_control.h"
#include "nav/nav_track.h"
#include "rk/rk_link.h"
#include "rk/rk_tx.h"
#include "rk/rk_protocol.h"
#include "safety/safety_monitor.h"
#include "servo/servo_bus.h"
#include "motor_bus/motor_bus_x42s.h"
#include <stdint.h>
#include <string.h>
#include <assert.h>

/* Include the TX implementation to drive one service step at a time. */
#include "../APP/rk/rk_tx.c"

#define EXPORT __declspec(dllexport)
static DMA_HandleTypeDef dma;
static DMA_HandleTypeDef dma_debug;
UART_HandleTypeDef huart4 = {.hdmarx = &dma};
UART_HandleTypeDef huart1 = {.hdmarx = &dma_debug};
test_gpio_t test_gpio_a;
static uint32_t now, mask, stop_count;
static struct {
    uint8_t *buf;
    uint16_t size, pos;
} rxc[2];
static uint8_t tx[8192];
static uint16_t tx_size;
static uint8_t stop;
static const uint8_t *dma_tx;
static uint16_t dma_tx_size;
static uint8_t dma_tx_is_debug;
static uint8_t abort_tx_fails, aborts;
static uint8_t test_cal_action, test_cal_point, test_cal_mask;
static uint16_t test_cal_speed, test_cal_closed, test_cal_center;
static uint16_t test_cal_open;

typedef struct {
    uint8_t data[RK_ACKQ_DEPTH][sizeof(rk_tx_item_t)];
    uint32_t depth, head, count;
} test_queue_t;

static test_queue_t queues[4];
static uint8_t queues_used;

osMessageQueueId_t osMessageQueueNew(uint32_t count, uint32_t size, const void *attr)
{
    (void)attr;
    assert(queues_used < 4U && count <= RK_ACKQ_DEPTH &&
           size == sizeof(rk_tx_item_t));
    test_queue_t *queue = &queues[queues_used++];
    *queue = (test_queue_t){.depth = count};
    return queue;
}

uint32_t osMessageQueueGetSpace(osMessageQueueId_t id)
{
    test_queue_t *queue = id;
    return queue->depth - queue->count;
}

int osMessageQueueGet(osMessageQueueId_t id, void *item, uint8_t *priority, uint32_t timeout)
{
    (void)priority;
    assert(timeout == 0U);
    test_queue_t *queue = id;
    if (queue->count == 0U) return osError;
    memcpy(item, queue->data[queue->head], sizeof(rk_tx_item_t));
    queue->head = (queue->head + 1U) % queue->depth;
    --queue->count;
    return osOK;
}

uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1U; }
void __set_PRIMASK(uint32_t i) { mask = i; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *p,uint16_t n)
{
    uint8_t index = (uint8_t)(u == &huart1);
    u->hdmarx->remaining = n;
    rxc[index].buf = p;
    rxc[index].size = n;
    rxc[index].pos = 0U;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *u)
{
    rk_link_rx_aborted(u == &huart4 ? RK_LINK_SOURCE_PRIMARY : RK_LINK_SOURCE_DEBUG);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t t)
{ (void)u; (void)p; (void)n; (void)t; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, const uint8_t *p, uint16_t n)
{
    assert((u == &huart4 || u == &huart1) && dma_tx == NULL);
    dma_tx = p;
    dma_tx_size = n;
    dma_tx_is_debug = (uint8_t)(u == &huart1);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *u)
{
    assert(u == &huart4 || u == &huart1);
    ++aborts;
    if (abort_tx_fails) return HAL_TIMEOUT;
    dma_tx = NULL;
    rk_tx_uart_aborted(u == &huart4 ? RK_LINK_SOURCE_PRIMARY : RK_LINK_SOURCE_DEBUG);
    return HAL_OK;
}

int osMessageQueuePut(osMessageQueueId_t id, const void *item, uint8_t priority, uint32_t timeout)
{
    (void)priority;
    assert(timeout == 0U);
    test_queue_t *queue = id;
    if (queue->count == queue->depth) return osError;
    memcpy(queue->data[(queue->head + queue->count) % queue->depth], item, sizeof(rk_tx_item_t));
    ++queue->count;
    return osOK;
}

static void finish_tx_dma(void)
{
    assert(dma_tx != NULL && (uint32_t)tx_size + dma_tx_size <= sizeof(tx));
    memcpy(tx + tx_size, dma_tx, dma_tx_size);
    tx_size += dma_tx_size;
    dma_tx = NULL;
    if (dma_tx_is_debug) rk_tx_debug_uart_complete();
    else rk_tx_uart_complete();
    dma_tx_is_debug = 0U;
}

void safety_beat(uint8_t id) { (void)id; }
void chassis_post_stop(uint8_t emergency) { (void)emergency; stop = 1U; ++stop_count; }
void safety_request_estop(uint8_t reason) { chassis_post_stop(reason); }
void chassis_request_motor_reinit(void) { }
uint8_t chassis_request_service_reset(void) { return 1U; }
uint8_t chassis_is_safe_stopped(void) { return 1U; }
void chassis_request_wheel_debug(uint8_t wheel,int16_t rpm) { (void)wheel; (void)rpm; }
void chassis_request_all_wheels_debug(int16_t rpm) { (void)rpm; }
void ops_link_set_position_scale(float scale) { (void)scale; }
uint8_t ops_link_queue_command(const char *text, uint8_t length) { (void)text; (void)length; return 0U; }
void ops_link_get_pose(ops_pose_t *pose, uint32_t tick) { (void)tick; *pose = (ops_pose_t){0}; }
void chassis_odom_apply(ops_pose_t *pose, uint32_t tick) { (void)pose; (void)tick; }
void chassis_odom_status(rk_chassis_status_t *status) { (void)status; }
static int32_t last_gate = -1;
EXPORT int32_t test_last_gate(void) { return last_gate; }
void arm_command(uint8_t op,uint8_t axis,int32_t pos,uint16_t speed,uint16_t accel)
{
    if (op == 29U && axis == 2U) last_gate = pos;
    (void)speed; (void)accel;
}
void arm_command_multi(const arm_multi_cmd_t *cmd) { (void)cmd; }
void servo_set_zero_now(void) { }
void servo_set_baud_fast(uint32_t baud) { (void)baud; }
void servo_set_id(uint8_t id) { (void)id; }
void servo_reset_counters(void) { }
void servo_set_torque(uint8_t enabled)
{
    test_cal_action = 7U;
    test_cal_mask = enabled;
}
void servo_calibrate_midpoint(void)
{
    test_cal_action = 7U;
    test_cal_mask = 2U;
}
void servo_calibration_enter(void) { test_cal_action = 1U; }
void servo_calibration_exit(void) { test_cal_action = 2U; }
uint8_t servo_calibration_capture(uint8_t point)
{
    test_cal_action = 3U;
    test_cal_point = point;
    return 1U;
}
uint8_t servo_calibration_set_points(uint8_t mask, uint16_t closed_raw,
                                     uint16_t center_raw, uint16_t open_raw)
{
    test_cal_action = 4U;
    test_cal_mask = mask;
    test_cal_closed = closed_raw;
    test_cal_center = center_raw;
    test_cal_open = open_raw;
    return mask == 7U;
}
uint8_t servo_calibration_apply(uint8_t point, uint16_t speed)
{
    test_cal_action = 5U;
    test_cal_point = point;
    test_cal_speed = speed;
    return 1U;
}
void servo_calibration_clear(void) { test_cal_action = 6U; }
void servo_calibration_reject(uint8_t error)
{
    test_cal_action = 8U;
    test_cal_mask = error;
}
void servo_calibration_get_status(servo_calibration_status_t *out)
{
    memset(out, 0, sizeof(*out));
}
uint8_t servo_set_position(uint16_t pos,uint16_t speed,uint16_t ms)
{ (void)pos; (void)speed; (void)ms; return 0U; }
uint8_t servo_set_aux_position(uint8_t id,uint16_t pos,uint16_t speed,uint16_t ms)
{ (void)id; (void)pos; (void)speed; (void)ms; return 0U; }

EXPORT void test_board_init(void)
{
    segment_route_cancel(0U);
    now = stop_count = 0U;
    tx_size = 0U;
    queues_used = abort_tx_fails = aborts = 0U;
    test_cal_action = test_cal_point = test_cal_mask = 0U;
    test_cal_speed = test_cal_closed = test_cal_center = 0U;
    test_cal_open = 0U;
    dma_tx = NULL;
    dma_tx_is_debug = 0U;
    memset(rxc, 0, sizeof(rxc));
    stop = 0U;
    nav_track_init();
    rk_link_init();
    rk_tx_init();
    rk_link_set_chassis_motion_allowed(1U);
    now = 1000U;
}

EXPORT void test_board_rx(const uint8_t *p, uint16_t n, uint8_t idle)
{
    if (rxc[0].buf == NULL) return;
    for (uint16_t i = 0; i < n; ++i) {
        rxc[0].buf[rxc[0].pos++] = p[i];
        if (rxc[0].pos == rxc[0].size) rxc[0].pos = 0U;
        dma.remaining = rxc[0].size - rxc[0].pos;
        if (rxc[0].pos == rxc[0].size / 2U || rxc[0].pos == 0U)
            rk_link_uart_rx_event(
                rxc[0].pos == 0U ? rxc[0].size : rxc[0].pos);
    }
    if (idle) rk_link_uart_rx_event(rxc[0].pos);
}

EXPORT void test_board_debug_rx(const uint8_t *p, uint16_t n, uint8_t idle)
{
    if (rxc[1].buf == NULL) return;
    for (uint16_t i = 0; i < n; ++i) {
        rxc[1].buf[rxc[1].pos++] = p[i];
        if (rxc[1].pos == rxc[1].size) rxc[1].pos = 0U;
        dma_debug.remaining = rxc[1].size - rxc[1].pos;
        if (rxc[1].pos == rxc[1].size / 2U || rxc[1].pos == 0U)
            rk_link_debug_uart_rx_event(
                rxc[1].pos == 0U ? rxc[1].size : rxc[1].pos);
    }
    if (idle) rk_link_debug_uart_rx_event(rxc[1].pos);
}

EXPORT void test_board_old_dma_event(void)
{
    rk_link_uart_rx_event(rxc[0].size / 2U);
}
EXPORT void test_board_poll(void) { rk_link_poll(); }

static float test_balance[2];
EXPORT void test_segment_balance(float *out)
{
    out[0]=test_balance[0];
    out[1]=test_balance[1];
}

EXPORT void test_segment_tick(uint32_t ms,uint32_t sample,uint32_t generation,
                              const float *xyz,uint8_t flags,float *output,uint8_t *report)
{
    now=ms;
    ops_pose_t pose={.generation=generation,.last_pose_ms=sample,.ready=1,
                     .valid=(flags&1U),.raw_x_mm=xyz[0],.raw_y_mm=xyz[1],.yaw_deg=xyz[2]};
    uint8_t stationary=(flags&2U)!=0,allowed=(flags&4U)!=0 && !stop;
    stop=0;
    rk_link_service_segments(stationary,allowed);
    route_output_t cmd;
    segment_route_tick(&pose,ms,allowed && rk_link_segments_current(),stationary,&cmd);
    rk_link_set_nav_active(segment_route_busy());
    output[0]=cmd.forward_mm_s;
    output[1]=cmd.left_mm_s;
    output[2]=cmd.yaw_deg_s;
    test_balance[0]=cmd.balance_fl;
    test_balance[1]=cmd.balance_fr;
    route_report_t snapshot;
    segment_route_snapshot(&snapshot);
    segment_route_encode(&snapshot,report);
}

EXPORT void test_board_service(uint32_t ms, uint8_t stationary, uint8_t allowed, nav_output_t *out)
{
    now = ms;
    if (stop) { nav_track_cancel(); stop = 0U; }
    rk_link_service_nav(stationary, allowed, now);
    nav_track_update(now, allowed, stationary, out);
    rk_link_set_nav_active(nav_track_running());
}

EXPORT void test_board_pose(float x, float y, float yaw, uint32_t generation, uint32_t stamp, uint32_t ms)
{
    now = ms;
    ops_pose_t p = {.generation = generation, .last_pose_ms = stamp, .valid = 1U, .ready = 1U,
                    .sequence = stamp, .yaw_deg = yaw};
#if OPS_COORD_USE_DISPLAY
    p.x_mm = y; p.y_mm = x;
#else
    p.x_mm = x; p.y_mm = y;
#endif
    nav_track_observe(&p, ms);
}

EXPORT void test_board_snapshot(nav_snapshot_t *s) { nav_track_snapshot(s); }

EXPORT void test_segment_publish(void)
{
    route_report_t report;
    segment_route_snapshot(&report);
    if (report.token) rk_tx_segment_status(&report);
}

EXPORT uint16_t test_board_tx(uint8_t *p, uint16_t max)
{
    do {
        rk_tx_service(now);
        if (dma_tx == NULL) break;
        finish_tx_dma();
    } while (1);
    uint16_t n = tx_size < max ? tx_size : max;
    memcpy(p, tx, n);
    memmove(tx, tx+n, tx_size-n);
    tx_size -= n;
    return n;
}

EXPORT uint16_t test_board_debug_tx(uint8_t *p, uint16_t max, uint32_t ms)
{
    now = ms;
    do {
        rk_tx_debug_service(now);
        if (dma_tx == NULL) break;
        finish_tx_dma();
    } while (1);
    uint16_t n = tx_size < max ? tx_size : max;
    memcpy(p, tx, n);
    memmove(tx, tx+n, tx_size-n);
    tx_size -= n;
    return n;
}

EXPORT int32_t test_board_command_vx(uint32_t ms)
{
    rk_velocity_command_t command;
    now = ms;
    if (!rk_link_get_command(&command, ms)) return 0x7FFFFFFF;
    return command.vx_mm_s;
}

EXPORT void test_board_send_ops_text(const uint8_t *text, uint8_t length)
{
    rk_link_send_ops_text((const char *)text, length);
}

EXPORT void test_board_tx_regression(void)
{
    /* Feed the production 0x86 encoder and UART4 DMA queue. */
    test_board_init();
    arm_status_t z = {0};
    z.addr = 5U;
    z.z_home_detail = 0x8CU;
    z.z_return_cmm = 1065U;
    rk_link_send_arm_status(&z);
    uint8_t frame[64];
    assert(test_board_tx(frame, sizeof(frame)) == 46U);
    assert(frame[3] == 0x86U && rk_protocol_read_u16(frame + 6U) == 36U);
    assert(frame[8U+33U] == 0x8CU && rk_protocol_read_u16(frame + 8U+34U) == 1065U);
    assert(rk_protocol_read_u16(frame + 44U) == rk_protocol_crc16(frame + 2U, 42U));
    test_board_init();
    arm_status_t r = {0};
    r.axis = ARM_AXIS_R;
    r.addr = 7U;
    r.r_rotate_min_z_cmm = 5037U;
    rk_link_send_arm_status(&r);
    assert(test_board_tx(frame, sizeof(frame)) == 46U);
    assert(frame[3] == 0x86U && frame[11] == 2U);
    assert(frame[41] == 29U && rk_protocol_read_u16(frame + 42U) == 5037U);
    assert(rk_protocol_read_u16(frame + 44U) == rk_protocol_crc16(frame + 2U, 42U));
    test_board_init();
    rk_link_send_ops_text("STATUS", 6U);
    rk_tx_nav_ack(1U, NAV_CMD_BEGIN, NAV_OK);
    rk_tx_service(now);
    assert(dma_tx && dma_tx[3] == NAV_CMD_ACK);
    uint8_t first[14];
    assert(sizeof(first) == dma_tx_size);
    memcpy(first, dma_tx, sizeof(first));
    rk_tx_nav_ack(2U, NAV_CMD_DATA, NAV_OK);
    rk_tx_service(now + 1U);
    assert(memcmp(first, dma_tx, sizeof(first)) == 0);
    finish_tx_dma();
    rk_tx_service(now + 1U);
    assert(dma_tx && dma_tx[3] == NAV_CMD_ACK && rk_protocol_read_u16(dma_tx + 8U) == 2U);
    rk_tx_service(now + 1U + RK_TX_TIMEOUT_MS);
    assert(aborts == 1U && dma_tx && dma_tx[3] == RK_MSG_OPS_TEXT);
    abort_tx_fails = 1U;
    rk_tx_service(now + 1U + 2U*RK_TX_TIMEOUT_MS);
    assert(aborts == 2U && dma_tx[3] == RK_MSG_OPS_TEXT);
    rk_tx_nav_ack(3U, NAV_CMD_COMMIT, NAV_OK);
    rk_tx_service(now + 100U);
    assert(aborts == 2U && dma_tx[3] == RK_MSG_OPS_TEXT);
}

EXPORT void test_board_uart_error(void) { rk_link_uart_error(); }
EXPORT uint32_t test_board_stops(void) { return stop_count; }
EXPORT uint32_t test_board_gripper_cal_state(void)
{
    return ((uint32_t)test_cal_action << 24U) |
           ((uint32_t)test_cal_point << 16U) |
           ((uint32_t)test_cal_mask << 8U);
}
EXPORT uint32_t test_board_gripper_cal_speed(void) { return test_cal_speed; }
EXPORT uint32_t test_board_gripper_cal_values(uint8_t index)
{
    if (index == 0U) return test_cal_closed;
    if (index == 1U) return test_cal_center;
    return test_cal_open;
}
EXPORT uint32_t test_board_bad_frames(void)
{
    rk_link_stats_t stats;
    rk_link_get_stats(&stats);
    return stats.bad_frames;
}

EXPORT int32_t test_board_manual(void)
{
    rk_velocity_command_t c;
    return rk_link_get_command(&c, now) ? c.vx_mm_s : 0;
}

EXPORT void test_board_yaw_debug(nav_yaw_control_debug_t *out)
{
    nav_track_yaw_debug(out);
}


/* Unused telemetry sources in this simulated board. */
void chassis_read_status(rk_chassis_status_t *s)
{ memset(s,0,sizeof(*s));nav_track_snapshot(&s->route);s->uptime_ms=now; }
/* The 25 ms TX slot makes the diagnostic publisher reachable even
 * when the host's scheduler tick is a constant. Supply clean snapshots. */
uint8_t arm_last_profile_fault(void) { return 0U; }
void chassis_get_motor_fault_diag(uint8_t *source, uint8_t *wheel, uint8_t *flags,
                                  uint8_t status[4], uint8_t *seen,
                                  uint8_t *disabled, uint8_t *special)
{
    *source = *wheel = *flags = *seen = *disabled = *special = 0U;
    memset(status, 0, 4U);
}
uint16_t chassis_get_loop_period_max_ms(void) { return 20U; }
uint16_t chassis_get_loop_period_last_ms(void) { return 20U; }
void chassis_read_timing(uint32_t *us, uint32_t *missed) { *us = *missed = 0U; }
void system_tasks_read_stack_space(uint8_t free_words[8]) { memset(free_words, 0, 8U); }
uint8_t arm_get_status(uint8_t a,arm_status_t *s) { (void)a;(void)s;return 0U; }
uint8_t arm_get_cmd_queue_count(uint8_t a) { (void)a;return 0U; }
uint8_t safety_get_flags(void) { return 0U; }
uint8_t safety_get_miss_count(void) { return 0U; }
uint8_t safety_is_wdg_enabled(void) { return 0U; }
void motor_bus_x42s_get_stats(motor_bus_x42s_stats_t *s) { memset(s,0,sizeof(*s)); }
HAL_StatusTypeDef motor_bus_x42s_clear_position(uint8_t a) { (void)a; return HAL_OK; }
uint8_t motor_bus_x42s_get_clear_seq(uint8_t a,uint8_t *v) { (void)a;*v=0;return 0; }
uint8_t motor_bus_x42s_get_clear_status(uint8_t a,uint8_t *v) { (void)a;*v=0;return 0; }
void motor_bus_x42s_get_tx_counters(uint16_t *a,uint16_t *b) { *a=*b=0; }
uint32_t motor_bus_x42s_get_reply_latency_max_us(void) { return 0; }
uint16_t motor_bus_x42s_get_tx_queue_space(void) { return 0; }
void motor_bus_x42s_get_query_debug(uint16_t *a,uint16_t *b,uint16_t *c,uint8_t *d,uint8_t *e)
{*a=*b=*c=0;*d=*e=0;}
void servo_get_status(uint8_t *a,uint8_t *b) { *a=*b=0; }
uint8_t servo_get_position(uint16_t *a,uint32_t *b) { *a=*b=0;return 0; }
void servo_get_counters(uint16_t *a,uint16_t *b) { *a=*b=0; }
uint32_t servo_get_baud(void) { return 0; }
void servo_get_raw(uint16_t *a,uint8_t *b) { *a=*b=0; }
uint8_t servo_get_telemetry(servo_telemetry_t *t) { memset(t,0,sizeof(*t));return 0; }
uint8_t servo_get_zero(uint16_t *a) { *a=0;return 0; }
int16_t servo_get_rel_deg_x10(void) { return 0; }
