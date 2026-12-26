#include "rk/rk_tx.h"
#include "rk/rk_link.h"
#include "arm/arm_control.h"
#include "rk/rk_protocol.h"
#include "config/config_app.h"
#include "chassis/chassis_control.h"
#include "chassis/chassis_odometry.h"
#include "ops/ops_link.h"
#include "motor_bus/motor_bus_x42s.h"
#include "safety/safety_monitor.h"
#include "system/system_tasks.h"
#include "system/uart_abort.h"
#include "servo/servo_bus.h"
#include "usart.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include <string.h>

/* UART4 and USART1 each get an independent DMA queue and sequence space. */
#define RK_TXQ_DEPTH      8U
#define RK_ACKQ_DEPTH     12U
#define RK_TX_WAKE_FLAG 1U
#define RK_TXQ_MAXLEN   128U
#define RK_TX_TIMEOUT_MS 15U
#define RK_GRIP_PERIOD_MS 25U
#define RK_GRIP_OFFSET_MS 18U
#define RK_STATUS_FRAME_SIZE (RK_PROTOCOL_HEADER_SIZE + RK_STATUS_PAYLOAD_SIZE + RK_PROTOCOL_CRC_SIZE)
#if RK_STATUS_FRAME_SIZE > RK_TXQ_MAXLEN
#error Chassis status must fit in one TX queue item
#endif

typedef struct
{
    uint16_t len;
    uint8_t data[RK_TXQ_MAXLEN];
} rk_tx_item_t;

static osMessageQueueId_t rk_txq_id;
static volatile uint32_t rk_tx_drops;
static osMessageQueueId_t rk_ackq_id;
static osMessageQueueId_t rk_debug_txq_id;
static osMessageQueueId_t rk_debug_ackq_id;
static osThreadId_t rk_tx_thread;
static uint16_t tx_sequence;
static uint16_t debug_tx_sequence;
static rk_tx_item_t startup_failure_tx_item;
static volatile uint8_t startup_failure_tx_pending;
/* Keep the frame intact until TC or a confirmed DMA abort. */
static rk_tx_item_t rk_tx_dma_item;
static uint32_t rk_tx_deadline_ms;
static volatile uint8_t rk_tx_active, rk_tx_done, rk_tx_fault;
static uint8_t rk_tx_quarantined;
static uart_abort_t rk_tx_abort;
static rk_tx_item_t rk_debug_tx_dma_item;
static uint32_t rk_debug_tx_deadline_ms;
static volatile uint8_t rk_debug_tx_active, rk_debug_tx_done,
                        rk_debug_tx_fault;
static uint8_t rk_debug_tx_quarantined;
static uart_abort_t rk_debug_tx_abort;

static void rk_tx_nav_status(const rk_chassis_status_t *status);
static void rk_tx_segment_status(const route_report_t *r);
static void rk_tx_stamp_frames(uint8_t *bytes, uint16_t length,
                               uint16_t *sequence);
static void rk_link_send_arm_status(const arm_status_t *status);
static void rk_link_send_diag_status(void);
#if SERVO_ENABLE
static void rk_link_send_gripper_status(void);
static void rk_link_send_gripper_cal_status(void);
#endif

static void publish_telemetry(uint32_t slot)
{
    rk_chassis_status_t snapshot;
    chassis_read_status(&snapshot);
    if ((slot & 1U) == 0U) {
        ops_pose_t pose;
        uint32_t now = HAL_GetTick();
        ops_link_get_pose(&pose, now);
        chassis_odom_apply(&pose, now);
        chassis_odom_status(&snapshot);
        rk_link_send_status(&snapshot);
        if (!snapshot.segments.token) rk_tx_nav_status(&snapshot);
#if SERVO_ENABLE
        if (slot % 4U == 0U)
            rk_link_send_gripper_cal_status();
#endif
        if (slot % 20U == 0U) rk_link_send_diag_status();
    }
    /* 视觉伺服需要高频位置/状态：X、R 每 50ms(20Hz) 上报，Z 每 100ms(10Hz, 奇数拍)。
     * 偶数拍最多 6 帧，夹爪位置错峰独立上报。 */
    if (snapshot.segments.token) rk_tx_segment_status(&snapshot.segments);
    arm_status_t arm_status;
    if ((slot & 1U) != 0U && arm_get_status(ARM_AXIS_Z, &arm_status))
        rk_link_send_arm_status(&arm_status);
    if (arm_get_status(ARM_AXIS_X, &arm_status))
        rk_link_send_arm_status(&arm_status);
    if (arm_get_status(ARM_AXIS_R, &arm_status))
        rk_link_send_arm_status(&arm_status);
}

static void note_tx_drop(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    ++rk_tx_drops;
    __set_PRIMASK(irq);
}

static void rk_tx_service(uint32_t now)
{
    if (rk_tx_quarantined) return;
    if (rk_tx_active) {
        if (rk_tx_abort.pending || rk_tx_fault ||
            (!rk_tx_done && (int32_t)(now - rk_tx_deadline_ms) >= 0)) {
            if (!rk_tx_abort.pending) note_tx_drop();
            HAL_StatusTypeDef result = uart_abort_step(
                &rk_tx_abort, &huart4, HAL_UART_AbortTransmit_IT, now, RK_TX_TIMEOUT_MS);
            if (result == HAL_BUSY) return;
            if (result != HAL_OK) {
                rk_tx_quarantined = 1U;
                return;
            }
        } else if (!rk_tx_done) {
            return;
        }
        rk_tx_active = rk_tx_done = rk_tx_fault = 0U;
    }

    if (osMessageQueueGet(rk_ackq_id, &rk_tx_dma_item, NULL, 0U) != osOK &&
        osMessageQueueGet(rk_txq_id, &rk_tx_dma_item, NULL, 0U) != osOK) return;
    rk_tx_stamp_frames(rk_tx_dma_item.data, rk_tx_dma_item.len,
                       &tx_sequence);
    rk_tx_deadline_ms = now + RK_TX_TIMEOUT_MS;
    rk_tx_active = 1U;
    if (HAL_UART_Transmit_DMA(&huart4, rk_tx_dma_item.data, rk_tx_dma_item.len) != HAL_OK) {
        rk_tx_fault = 1U;
        rk_tx_deadline_ms = now + 1U;
    }
}

static void rk_tx_debug_service(uint32_t now)
{
    if (rk_debug_tx_quarantined) return;
    if (rk_debug_tx_active) {
        if (rk_debug_tx_abort.pending || rk_debug_tx_fault ||
            (!rk_debug_tx_done &&
             (int32_t)(now - rk_debug_tx_deadline_ms) >= 0)) {
            if (!rk_debug_tx_abort.pending) note_tx_drop();
            HAL_StatusTypeDef result = uart_abort_step(&rk_debug_tx_abort, &huart1,
                HAL_UART_AbortTransmit_IT, now, RK_TX_TIMEOUT_MS);
            if (result == HAL_BUSY) return;
            if (result != HAL_OK) {
                rk_debug_tx_quarantined = 1U;
                return;
            }
        } else if (!rk_debug_tx_done) {
            return;
        }
        rk_debug_tx_active = rk_debug_tx_done = rk_debug_tx_fault = 0U;
    }

    if (osMessageQueueGet(rk_debug_ackq_id, &rk_debug_tx_dma_item,
                          NULL, 0U) != osOK &&
        osMessageQueueGet(rk_debug_txq_id, &rk_debug_tx_dma_item,
                          NULL, 0U) != osOK) return;
    rk_tx_stamp_frames(rk_debug_tx_dma_item.data,
                       rk_debug_tx_dma_item.len, &debug_tx_sequence);
    rk_debug_tx_deadline_ms = now + RK_TX_TIMEOUT_MS;
    rk_debug_tx_active = 1U;
    if (HAL_UART_Transmit_DMA(&huart1, rk_debug_tx_dma_item.data,
                              rk_debug_tx_dma_item.len) != HAL_OK) {
        rk_debug_tx_fault = 1U;
        rk_debug_tx_deadline_ms = now + 1U;
    }
}

void rk_tx_uart_complete(void)
{
    startup_failure_tx_pending = 0U;
    if (rk_tx_active) rk_tx_done = 1U;
    if (rk_tx_thread != NULL) (void)osThreadFlagsSet(rk_tx_thread, RK_TX_WAKE_FLAG);
}

void rk_tx_uart_error(void)
{
    startup_failure_tx_pending = 0U;
    if (rk_tx_active) rk_tx_fault = 1U;
    if (rk_tx_thread != NULL) (void)osThreadFlagsSet(rk_tx_thread, RK_TX_WAKE_FLAG);
}

void rk_tx_debug_uart_complete(void)
{
    if (rk_debug_tx_active) rk_debug_tx_done = 1U;
    if (rk_tx_thread != NULL)
        (void)osThreadFlagsSet(rk_tx_thread, RK_TX_WAKE_FLAG);
}

void rk_tx_debug_uart_error(void)
{
    if (rk_debug_tx_active) rk_debug_tx_fault = 1U;
    if (rk_tx_thread != NULL)
        (void)osThreadFlagsSet(rk_tx_thread, RK_TX_WAKE_FLAG);
}

void rk_tx_uart_aborted(uint8_t source)
{
    if (source == RK_LINK_SOURCE_PRIMARY) rk_tx_abort.completed = 1U;
    else rk_debug_tx_abort.completed = 1U;
    if (rk_tx_thread != NULL) (void)osThreadFlagsSet(rk_tx_thread, RK_TX_WAKE_FLAG);
}

void rk_tx_task(void *argument)
{
    uint32_t slot = 0U;
    uint32_t next_publish = osKernelGetTickCount();
#if SERVO_ENABLE
    /* 18 and 43 ms: keep clear of the 50 ms batch even with a
     * full OPS line and ACKs on both links. */
    uint32_t next_grip = next_publish + RK_GRIP_OFFSET_MS;
#endif
    (void)argument;
    rk_tx_thread = osThreadGetId();
    for (;;) {
        uint32_t now = osKernelGetTickCount();
        safety_beat(SAFETY_BEAT_RKTX);
        rk_tx_service(now);
        rk_tx_debug_service(now);
#if SERVO_ENABLE
        /* Service one frame per deadline, never a burst after a late wake.
         * ACK queues keep priority over all periodic traffic. */
        if ((int32_t)(now - next_grip) >= 0) {
            rk_link_send_gripper_status();
            next_grip += RK_GRIP_PERIOD_MS;
            if ((int32_t)(now - next_grip) >= 0) next_grip = now + RK_GRIP_PERIOD_MS;
        }
#endif
        if ((int32_t)(now - next_publish) >= 0) {
            publish_telemetry(slot++);
            next_publish += 50U;
            if ((int32_t)(now - next_publish) >= 0) next_publish = now + 50U;
        }
        rk_tx_service(osKernelGetTickCount());
        rk_tx_debug_service(osKernelGetTickCount());
        uint32_t wake = next_publish;
#if SERVO_ENABLE
        if ((int32_t)(next_grip - wake) < 0) wake = next_grip;
#endif
        uint32_t primary_deadline = rk_tx_abort.pending ?
            rk_tx_abort.deadline : rk_tx_deadline_ms;
        uint32_t debug_deadline = rk_debug_tx_abort.pending ?
            rk_debug_tx_abort.deadline : rk_debug_tx_deadline_ms;
        if (rk_tx_active && !rk_tx_quarantined && (int32_t)(primary_deadline - wake) < 0)
            wake = primary_deadline;
        if (rk_debug_tx_active && !rk_debug_tx_quarantined &&
            (int32_t)(debug_deadline - wake) < 0)
            wake = debug_deadline;
        now = osKernelGetTickCount();
        if ((int32_t)(wake - now) > 0)
            (void)osThreadFlagsWait(RK_TX_WAKE_FLAG, osFlagsWaitAny, wake - now);
    }
}

uint8_t rk_tx_init(void)
{
    rk_tx_active = rk_tx_done = rk_tx_fault = rk_tx_quarantined = 0U;
    rk_debug_tx_active = rk_debug_tx_done = rk_debug_tx_fault =
        rk_debug_tx_quarantined = 0U;
    rk_tx_abort = rk_debug_tx_abort = (uart_abort_t){0};
    rk_txq_id = osMessageQueueNew(RK_TXQ_DEPTH, sizeof(rk_tx_item_t), NULL);
    rk_ackq_id = osMessageQueueNew(RK_ACKQ_DEPTH, sizeof(rk_tx_item_t), NULL);
    rk_debug_txq_id =
        osMessageQueueNew(RK_TXQ_DEPTH, sizeof(rk_tx_item_t), NULL);
    rk_debug_ackq_id =
        osMessageQueueNew(RK_ACKQ_DEPTH, sizeof(rk_tx_item_t), NULL);
    return rk_txq_id != NULL && rk_ackq_id != NULL &&
           rk_debug_txq_id != NULL && rk_debug_ackq_id != NULL;
}

static uint8_t rk_tx_enqueue(osMessageQueueId_t queue, const uint8_t *frame, uint16_t len)
{
    rk_tx_item_t item;
    if (queue == NULL || len > sizeof(item.data)) return 0U;
    item.len = len;
    memcpy(item.data, frame, len);
    if (osMessageQueuePut(queue, &item, 0U, 0U) != osOK) {
        note_tx_drop();
        return 0U;
    }
    if (rk_tx_thread != NULL) (void)osThreadFlagsSet(rk_tx_thread, RK_TX_WAKE_FLAG);
    return 1U;
}

static uint8_t rk_tx_send(const uint8_t *frame, uint16_t len)
{
    uint8_t primary = rk_tx_enqueue(rk_txq_id, frame, len);
    (void)rk_tx_enqueue(rk_debug_txq_id, frame, len);
    return primary;
}

uint32_t rk_tx_error_count(void) { return rk_tx_drops; }

/* Stamp frames in wire order after dequeueing. Each UART has its own counter. */
static void rk_tx_stamp_frames(uint8_t *bytes, uint16_t length,
                               uint16_t *sequence)
{
    while (length >= RK_PROTOCOL_HEADER_SIZE + RK_PROTOCOL_CRC_SIZE) {
        uint16_t payload = rk_protocol_read_u16(bytes + 6U);
        uint32_t total = RK_PROTOCOL_HEADER_SIZE + (uint32_t)payload + RK_PROTOCOL_CRC_SIZE;
        if (total > length) return;
        rk_protocol_write_u16(bytes + 4U, ++*sequence);
        rk_protocol_write_u16(bytes + RK_PROTOCOL_HEADER_SIZE + payload,
                              rk_protocol_crc16(bytes + 2U, 6U + payload));
        bytes += total;
        length = (uint16_t)(length - total);
    }
}

void rk_tx_report_startup_failure(void)
{
    /* Only called before the scheduler. The TX task may not exist yet. */
    memset(&startup_failure_tx_item, 0, sizeof(startup_failure_tx_item));
    startup_failure_tx_item.len = RK_STATUS_FRAME_SIZE;
    startup_failure_tx_item.data[0] = RK_PROTOCOL_SOF_0;
    startup_failure_tx_item.data[1] = RK_PROTOCOL_SOF_1;
    startup_failure_tx_item.data[2] = RK_PROTOCOL_VERSION;
    startup_failure_tx_item.data[3] = RK_MSG_CHASSIS_STATUS;
    rk_protocol_write_u16(startup_failure_tx_item.data + 6U,
                          RK_STATUS_PAYLOAD_SIZE);
    rk_protocol_write_u32(
        startup_failure_tx_item.data + RK_PROTOCOL_HEADER_SIZE, HAL_GetTick());
    rk_protocol_write_u16(
        startup_failure_tx_item.data + RK_PROTOCOL_HEADER_SIZE + 14U, 0xFFFFU);
    startup_failure_tx_item.data[RK_PROTOCOL_HEADER_SIZE + 48U] =
        SAFETY_FLAG_STARTUP;
    rk_tx_stamp_frames(startup_failure_tx_item.data, startup_failure_tx_item.len,
                       &tx_sequence);
    startup_failure_tx_pending = 1U;
    if (HAL_UART_Transmit_DMA(&huart4, startup_failure_tx_item.data,
                              startup_failure_tx_item.len) != HAL_OK)
        startup_failure_tx_pending = 0U;
}

uint8_t rk_tx_startup_failure_pending(void)
{
    return startup_failure_tx_pending;
}

/* 诊断辅助：队列剩余空间 / 队列深度查询 */
static uint16_t sat_remaining_rk_tx(void)
{
    uint32_t space = rk_txq_id != NULL ? (uint32_t)osMessageQueueGetSpace(rk_txq_id) : 0U;
    return (uint16_t)(space > 0xFFFFU ? 0xFFFFU : space);
}

/* u32 饱和转换到 u16：统计值上报时防截断出错（封顶 0xFFFF） */
static uint16_t saturate_u16(uint32_t value)
{
    return value > 0xFFFFU ? 0xFFFFU : (uint16_t)value;
}

/* 武装/重新武装“单字节中断接收”；失败说明串口状态异常，交给 poll 恢复 */
/* 组装并发送底盘状态帧（type=0x81，payload 38 字节）：
 *   +0  u32 uptime_ms          +4  4×i16 四轮 RPM
 *   +12 u16 flags              +14 u16 最近接受序号（无则 0xFFFF）
 *   +16 u32 valid_frames       +20 u32 bad_frames
 *   +24 u16 rx_overruns        +26 u16 uart_errors（两者饱和到 u16）
 *   +28 4×i16 实测 RPM×10    +36 u16 实测值有效掩码
 * 发送用阻塞方式（10ms 超时），失败只记 tx_errors，不重试。 */
void rk_tx_nav_ack_from(uint8_t source, uint16_t sequence,
                        uint8_t op, uint8_t code)
{
    uint8_t f[RK_PROTOCOL_HEADER_SIZE + 4U + RK_PROTOCOL_CRC_SIZE] = {
        RK_PROTOCOL_SOF_0, RK_PROTOCOL_SOF_1, RK_PROTOCOL_VERSION, NAV_CMD_ACK
    };
    rk_protocol_write_u16(f + 6U, 4U);
    rk_protocol_write_u16(f + 8U, sequence);
    f[10] = op;
    f[11] = code;
    (void)rk_tx_enqueue(
        source == RK_LINK_SOURCE_DEBUG ? rk_debug_ackq_id : rk_ackq_id,
        f, sizeof(f));
}

void rk_tx_nav_ack(uint16_t sequence, uint8_t op, uint8_t code)
{
    rk_tx_nav_ack_from(RK_LINK_SOURCE_PRIMARY, sequence, op, code);
}

static void rk_tx_nav_status(const rk_chassis_status_t *s)
{
    const nav_snapshot_t *r = &s->route;
    uint8_t f[RK_PROTOCOL_HEADER_SIZE + 26U + RK_PROTOCOL_CRC_SIZE] = {
        RK_PROTOCOL_SOF_0, RK_PROTOCOL_SOF_1, RK_PROTOCOL_VERSION, RK_MSG_NAV_STATUS
    };
    uint8_t *p = f + RK_PROTOCOL_HEADER_SIZE;
    rk_protocol_write_u16(f + 6U, 26U);
    p[0] = NAV_UPLOAD_VERSION;
    p[1] = r->state;
    p[2] = r->error;
    p[3] = (r->calibrated ? 1U : 0U) | (r->pose_valid ? 2U : 0U) |
           ((s->flags & RK_STATUS_FLAG_MOTOR_READY) ? 4U : 0U) |
           ((s->flags & RK_STATUS_FLAG_SAFE_STOPPED) ? 8U : 0U) |
           ((s->flags & RK_STATUS_FLAG_EMERGENCY_STOP) ? 16U : 0U) |
           (s->ops_flags == 3U ? 32U : 0U) | (r->at_stop ? 64U : 0U);
    rk_protocol_write_u16(p + 4U, r->id);
    rk_protocol_write_u16(p + 6U, r->index);
    rk_protocol_write_u16(p + 8U, r->count);
    rk_protocol_write_i32(p + 10U, (int32_t)r->x);
    rk_protocol_write_i32(p + 14U, (int32_t)r->y);
    rk_protocol_write_i32(p + 18U, (int32_t)(r->yaw * 1000.0f));
    rk_protocol_write_u32(p + 22U, s->uptime_ms);
    (void)rk_tx_send(f, sizeof(f));
}

static void rk_tx_segment_status(const route_report_t *r)
{
    uint8_t f[RK_PROTOCOL_HEADER_SIZE+ROUTE_REPORT_BYTES+RK_PROTOCOL_CRC_SIZE]={
        RK_PROTOCOL_SOF_0,RK_PROTOCOL_SOF_1,RK_PROTOCOL_VERSION,ROUTE_REPORT
    };
    rk_protocol_write_u16(f+6,ROUTE_REPORT_BYTES);
    segment_route_encode(r,f+RK_PROTOCOL_HEADER_SIZE);
    (void)rk_tx_send(f,sizeof(f));
}

void rk_link_send_status(const rk_chassis_status_t *status)
{
    uint8_t tx_frame[RK_STATUS_FRAME_SIZE] = {0};
    uint8_t *payload;
    uint32_t i;
    rk_link_stats_t stats;

    tx_frame[0] = RK_PROTOCOL_SOF_0;
    tx_frame[1] = RK_PROTOCOL_SOF_1;
    tx_frame[2] = RK_PROTOCOL_VERSION;
    tx_frame[3] = RK_MSG_CHASSIS_STATUS;

    rk_protocol_write_u16(tx_frame + 6U, RK_STATUS_PAYLOAD_SIZE);

    rk_link_get_stats(&stats);
    payload = tx_frame + RK_PROTOCOL_HEADER_SIZE;
    rk_protocol_write_u32(payload + 0U, status->uptime_ms);
    for (i = 0U; i < 4U; ++i)
        rk_protocol_write_i16(payload + 4U + i * 2U, status->wheel_rpm[i]);
    rk_protocol_write_u16(payload + 12U, status->flags);
    rk_protocol_write_u16(payload + 14U, rk_rx_last_sequence());
    rk_protocol_write_u32(payload + 16U, stats.valid_frames);
    rk_protocol_write_u32(payload + 20U, stats.bad_frames);
    rk_protocol_write_u16(payload + 24U, saturate_u16(stats.rx_overruns));
    rk_protocol_write_u16(payload + 26U, saturate_u16(stats.uart_errors));
    for (i = 0U; i < 4U; ++i)
        rk_protocol_write_i16(payload + 28U + i * 2U,
                              status->actual_rpm_x10[i]);
    rk_protocol_write_u16(payload + 36U, status->actual_valid_mask);
    rk_protocol_write_i32(payload + 38U, status->x_mm);
    rk_protocol_write_i32(payload + 42U, status->y_mm);
    payload[46] = status->nav_state;
    payload[47] = status->ops_flags;
    payload[48] = status->safety_flags;
    rk_protocol_write_i32(payload + 49U, status->yaw_mdeg);
    rk_protocol_write_u16(payload + 53U, (uint16_t)status->nav_heading_cdeg);
    rk_protocol_write_u16(payload + 55U, (uint16_t)status->nav_yaw_err_cdeg);
    rk_protocol_write_i32(payload + 57U, status->wheel_x_mm);
    rk_protocol_write_i32(payload + 61U, status->wheel_y_mm);
    rk_protocol_write_i32(payload + 65U, status->wheel_yaw_mdeg);
    rk_protocol_write_u16(payload + 69U, status->odom_flags);
    rk_protocol_write_u16(payload + 71U, (uint16_t)status->odom_corr_mm_x10);
    rk_protocol_write_u16(payload + 73U, (uint16_t)status->odom_dbg_wheel0_mm);
    rk_protocol_write_u16(payload + 75U, (uint16_t)status->odom_dbg_wheel1_mm);
    rk_protocol_write_u16(payload + 77U, (uint16_t)status->odom_dbg_wheel2_mm);
    rk_protocol_write_u16(payload + 79U, (uint16_t)status->odom_dbg_wheel3_mm);
    rk_protocol_write_u16(payload + 81U, (uint16_t)status->odom_dbg_vx_mm);
    rk_protocol_write_u16(payload + 83U, (uint16_t)status->odom_dbg_vy_mm);
    rk_protocol_write_u16(payload + 85U, (uint16_t)status->odom_dbg_dyaw_cdeg);
    payload[87] = status->route.state;
    payload[88] = (uint8_t)(status->route.index > 255U ? 255U : status->route.index);
    payload[89] = (uint8_t)(status->route.count > 255U ? 255U : status->route.count);
    payload[90] = status->route.error;
    rk_protocol_write_u16(payload + 91U, status->route.id);
    rk_protocol_write_u16(payload + 93U, status->route.id);
    (void)rk_tx_send(tx_frame, sizeof(tx_frame));
}

/* OPS 任务将原文封装成 0x03 帧，RK 发送任务负责串行发送。 */
void rk_link_send_ops_text(const char *line, uint8_t length)
{
    static uint8_t tx_frame[RK_PROTOCOL_HEADER_SIZE + RK_OPS_TEXT_MAX +
                            RK_PROTOCOL_CRC_SIZE] = {0};
    

    if (line == NULL || length == 0U)
        return;
    if (length > RK_OPS_TEXT_MAX)
        length = (uint8_t)RK_OPS_TEXT_MAX;

    tx_frame[0] = RK_PROTOCOL_SOF_0;
    tx_frame[1] = RK_PROTOCOL_SOF_1;
    tx_frame[2] = RK_PROTOCOL_VERSION;
    tx_frame[3] = RK_MSG_OPS_TEXT;

    rk_protocol_write_u16(tx_frame + 6U, length);
    memcpy(tx_frame + RK_PROTOCOL_HEADER_SIZE, line, length);

    (void)rk_tx_send(tx_frame,
                   (uint16_t)(RK_PROTOCOL_HEADER_SIZE + length +
                              RK_PROTOCOL_CRC_SIZE));
}

/* R1 arm status 0x86 (36 bytes). Z home details or R height in bytes 33..35.
 *   [0] state  [1] fault  [2] flags  [3] 当前轴
 *   [4..7] 位置 i32（0.01mm）  [8..11] 目标 i32（0.01mm）
 *   [12..15] 驱动器原始位置 i32（0.1°）
 *   [16] 清零应答计数  [17] 总线状态（bit0 faulted, bit1 motion_blocked）
 *   [18..19] tx_failed 低 16 位  [20..21] queue_full 低 16 位  [22..23] 保留
 * 只能由 chassis 任务调用；通过 RkTxTask 广播到两路调试链路。 */
static void rk_link_send_arm_status(const arm_status_t *status)
{
    uint8_t tx_frame[RK_PROTOCOL_HEADER_SIZE + RK_ARM_STATUS_PAYLOAD_SIZE +
                     RK_PROTOCOL_CRC_SIZE] = {0};
    uint8_t *payload;
    
    float pos_mm;
    float target_mm;
    int32_t pos_cmm;
    int32_t target_cmm;
    motor_bus_x42s_stats_t stats;
    uint8_t clear_seq = 0U;
    uint8_t clear_status = 0U;

    if (status == NULL)
        return;

    memset(&stats, 0, sizeof(stats));
    motor_bus_x42s_get_stats(&stats);
    (void)motor_bus_x42s_get_clear_seq(status->addr, &clear_seq);
    (void)motor_bus_x42s_get_clear_status(status->addr, &clear_status);

    tx_frame[0] = RK_PROTOCOL_SOF_0;
    tx_frame[1] = RK_PROTOCOL_SOF_1;
    tx_frame[2] = RK_PROTOCOL_VERSION;
    tx_frame[3] = RK_MSG_ARM_STATUS;

    rk_protocol_write_u16(tx_frame + 6U, RK_ARM_STATUS_PAYLOAD_SIZE);

    pos_mm = status->position_mm;
    target_mm = status->target_mm;
    pos_cmm = (int32_t)(pos_mm >= 0.0f ? pos_mm * 100.0f + 0.5f
                                       : pos_mm * 100.0f - 0.5f);
    target_cmm = (int32_t)(target_mm >= 0.0f ? target_mm * 100.0f + 0.5f
                                             : target_mm * 100.0f - 0.5f);

    payload = tx_frame + RK_PROTOCOL_HEADER_SIZE;
    memset(payload, 0, RK_ARM_STATUS_PAYLOAD_SIZE);
    payload[0] = status->state;
    payload[1] = status->fault;
    payload[2] = status->flags;
    payload[3] = status->axis;
    rk_protocol_write_i32(payload + 4U, pos_cmm);
    rk_protocol_write_i32(payload + 8U, target_cmm);
    rk_protocol_write_i32(payload + 12U, status->position_tenths);
    payload[16] = clear_seq;
    payload[17] = (uint8_t)((stats.faulted != 0U ? 0x01U : 0U) |
                            (stats.motion_blocked != 0U ? 0x02U : 0U) |
                            (status->sw_home_enabled != 0U ? 0x04U : 0U) |
                            (status->lim_enabled != 0U ? 0x08U : 0U) |
                       (status->lim_raw != 0U ? 0x10U : 0U));
    rk_protocol_write_u16(payload + 18U, (uint16_t)(stats.tx_failed & 0xFFFFU));
    rk_protocol_write_u16(payload + 20U, (uint16_t)(stats.queue_full & 0xFFFFU));
    payload[22] = clear_status;
    {
        uint16_t fd_sent = 0U;
        uint16_t clear_sent = 0U;
        motor_bus_x42s_get_tx_counters(&fd_sent, &clear_sent);
        payload[23] = (uint8_t)((fd_sent + clear_sent) & 0xFFU);
    }
    /* [24..25] 本次运动实际使用的速度(0.1mm/s)，[26..27] 加速度(mm/s^2) */
    {
        uint16_t sp_cmm_s = (uint16_t)(status->move_speed_mm_s * 10.0f + 0.5f);
        uint16_t ac_mm_s2 = (uint16_t)(status->move_accel_mm_s2 + 0.5f);
        rk_protocol_write_u16(payload + 24U, sp_cmm_s);
        rk_protocol_write_u16(payload + 26U, ac_mm_s2);
    }
    /* [28..29] 当前 mm/rev（0.01 mm/rev）：行程校准结果回显 */
    {
        uint16_t mpr_cmm = (uint16_t)((status->mm_per_rev > 0.0f)
                                      ? (status->mm_per_rev * 100.0f + 0.5f)
                                      : 0.0f);
        rk_protocol_write_u16(payload + 28U, mpr_cmm);
        /* [30..31] 当前软上限（0.1mm） */
        rk_protocol_write_u16(payload + 30U,
            (uint16_t)((status->max_mm > 0.0f) ? (status->max_mm * 10.0f + 0.5f) : 0.0f));
    }

    /* [32] 最近一次命令被拒绝的原因（0=无 1=未回零 2=状态不允许 3=队列满） */
    payload[32] = status->last_reject;
    if (status->axis == ARM_AXIS_R)
    {
        payload[33] = ARM_CMD_SET_ROTATE_MIN_Z;
        rk_protocol_write_u16(payload + 34U, status->r_rotate_min_z_cmm);
    }
    else if (status->state == ARM_STATE_FAULT && status->fault == ARM_FAULT_MOTOR &&
             !(status->axis == ARM_AXIS_Z && status->z_home_detail >= 0x80U) &&
             status->profile_fault_detail != 0U)
    {
        payload[33] = (uint8_t)(0xE0U | (status->profile_fault_detail & 0x0FU));
        payload[34] = status->profile_fault_mf;
        payload[35] = (uint8_t)(stats.tx_failed & 0xFFU);
    }
    else
    {
        payload[33] = status->z_home_detail;
        rk_protocol_write_u16(payload + 34U, status->z_return_cmm);
    }

    (void)rk_tx_send(tx_frame, (uint16_t)sizeof(tx_frame));
}


/* 上行：诊断帧 0x88（64B）
 *   [0..3] uptime_ms  [4..7] free heap  [8..11] min ever free heap
 *   [12..13] emm 回帧延迟最大值(us)  [14..15] 底盘控制周期最大值(ms)
 *   [16..23] 各任务栈高水位(字) 顺序：safety/emm/chassis/arm/linkRx/monitor/rkTx/default
 *   [24] rk tx 队列剩余 [25] 最近一次定位 MOTOR 轴号:子码  [26] arm 命令队列0  [27] arm 命令队列1
 *   [28] emm tx 队列剩余  [29] 安全标志  [30] UART RX标志  [31] 有效帧低8位
 *   [56] 电机故障来源 [57] 故障轮 [58] 故障时状态位 [59] 状态有效掩码
 *   [60] 未使能掩码 [61] 状态特殊位(bit2/3)掩码 [62] ACK失败低8位
 *   [63] 可选运动ACK漏应答低8位
 * 由 RkTxTask 每 1s 调用一次。
 */
static void rk_link_send_diag_status(void)
{
    uint8_t tx_frame[RK_PROTOCOL_HEADER_SIZE + RK_DIAG_STATUS_PAYLOAD_SIZE +
                     RK_PROTOCOL_CRC_SIZE] = {0};
    uint8_t *payload;
    
    rk_link_stats_t stats;
    motor_bus_x42s_stats_t bus_stats;
    uint8_t fault_source, fault_wheel, fault_flags;
    uint8_t wheel_status[4], status_seen, status_disabled, status_special;

    rk_link_get_stats(&stats);
    motor_bus_x42s_get_stats(&bus_stats);
    chassis_get_motor_fault_diag(&fault_source, &fault_wheel, &fault_flags,
                                 wheel_status, &status_seen, &status_disabled,
                                 &status_special);
    tx_frame[0] = RK_PROTOCOL_SOF_0;
    tx_frame[1] = RK_PROTOCOL_SOF_1;
    tx_frame[2] = RK_PROTOCOL_VERSION;
    tx_frame[3] = RK_MSG_DIAG_STATUS;

    rk_protocol_write_u16(tx_frame + 6U, RK_DIAG_STATUS_PAYLOAD_SIZE);

    payload = tx_frame + RK_PROTOCOL_HEADER_SIZE;
    memset(payload, 0, RK_DIAG_STATUS_PAYLOAD_SIZE);
    rk_protocol_write_u32(payload + 0U, HAL_GetTick());
    rk_protocol_write_u32(payload + 4U, (uint32_t)xPortGetFreeHeapSize());
    rk_protocol_write_u32(payload + 8U, (uint32_t)xPortGetMinimumEverFreeHeapSize());
    rk_protocol_write_u16(payload + 12U,
                          (uint16_t)(motor_bus_x42s_get_reply_latency_max_us() & 0xFFFFU));
    rk_protocol_write_u16(payload + 14U, chassis_get_loop_period_max_ms());

    system_tasks_read_stack_space(payload + 16U);
    payload[24] = (uint8_t)(sat_remaining_rk_tx() & 0xFFU);
    payload[25] = arm_last_profile_fault();
    payload[26] = (uint8_t)(arm_get_cmd_queue_count(0U) & 0xFFU);
    payload[27] = (uint8_t)(arm_get_cmd_queue_count(1U) & 0xFFU);
    payload[28] = (uint8_t)(motor_bus_x42s_get_tx_queue_space() & 0xFFU);
    payload[29] = safety_get_flags();
    /* [30] UART4/USART1 RX 状态：低两位 UART4，高两位 USART1 */
    payload[30] = rk_rx_dma_flags();
    payload[31] = (uint8_t)(stats.valid_frames > 255U ? 255U : stats.valid_frames);
    /* [32] PA1(UART4_RX 引脚电平) [33] PA0(UART4_TX 引脚电平)：诊断线缆 */
    payload[32] = (uint8_t)((GPIOA->IDR & GPIO_PIN_1) != 0U ? 1U : 0U);
    payload[33] = (uint8_t)((GPIOA->IDR & GPIO_PIN_0) != 0U ? 1U : 0U);
    {
        uint16_t q_sent = 0U, q_timeout = 0U, q_pending = 0U;
        uint8_t q_valid = 0U, q_offline = 0U;
        motor_bus_x42s_get_query_debug(&q_sent, &q_timeout, &q_pending, &q_valid, &q_offline);
        rk_protocol_write_u16(payload + 34U, q_sent);
        rk_protocol_write_u16(payload + 36U, q_timeout);
        rk_protocol_write_u16(payload + 38U, q_pending);
        payload[40] = q_valid;
        payload[41] = q_offline;
    }
    uint32_t control_us, missed;
    chassis_read_timing(&control_us, &missed);
    rk_protocol_write_u32(payload + 42U, control_us);
    rk_protocol_write_u32(payload + 46U, missed);
    {
        uint16_t primary_seq, debug_seq;
        uint8_t motion_source, nav_source;
        rk_rx_sequence_snapshot(&primary_seq, &debug_seq);
        rk_rx_owner_snapshot(&motion_source, &nav_source);
        rk_protocol_write_u16(payload + 50U, primary_seq);
        rk_protocol_write_u16(payload + 52U, debug_seq);
        payload[54] = motion_source;
        payload[55] = nav_source;
    payload[56] = fault_source;
    payload[57] = fault_wheel;
    payload[58] = fault_flags;
    payload[59] = status_seen;
    payload[60] = status_disabled;
    payload[61] = status_special;
    payload[62] = (uint8_t)(bus_stats.tx_failed & 0xFFU);
    payload[63] = (uint8_t)(bus_stats.optional_ack_misses & 0xFFU);
    }

    (void)rk_tx_send(tx_frame, (uint16_t)sizeof(tx_frame));
}

/* 夹爪三点校准帧 0x89：每 200 ms 或由上层读取后持久化。 */
static void rk_link_send_gripper_cal_status(void)
{
    uint8_t tx_frame[RK_PROTOCOL_HEADER_SIZE +
                     RK_GRIPPER_CAL_STATUS_PAYLOAD_SIZE +
                     RK_PROTOCOL_CRC_SIZE] = {0};
    uint8_t *payload;
    servo_calibration_status_t cal;

    servo_calibration_get_status(&cal);
    tx_frame[0] = RK_PROTOCOL_SOF_0;
    tx_frame[1] = RK_PROTOCOL_SOF_1;
    tx_frame[2] = RK_PROTOCOL_VERSION;
    tx_frame[3] = RK_MSG_GRIPPER_CAL_STATUS;
    rk_protocol_write_u16(
        tx_frame + 6U, RK_GRIPPER_CAL_STATUS_PAYLOAD_SIZE);

    payload = tx_frame + RK_PROTOCOL_HEADER_SIZE;
    payload[0] =
        (cal.active ? 0x01U : 0U) |
        (cal.valid ? 0x02U : 0U) |
        (cal.torque_enabled ? 0x04U : 0U) |
        (cal.captured_mask == SERVO_CAL_POINT_MASK ? 0x08U : 0U);
    payload[1] = cal.captured_mask;
    payload[2] = cal.last_result;
    payload[3] = cal.last_error;
    rk_protocol_write_u16(payload + 4U, cal.current_raw);
    rk_protocol_write_u16(payload + 6U, cal.closed_raw);
    rk_protocol_write_u16(payload + 8U, cal.center_raw);
    rk_protocol_write_u16(payload + 10U, cal.open_raw);
    rk_protocol_write_u16(payload + 12U, cal.position_age_ms);
    payload[14] = 1U; /* calibration payload schema */
    payload[15] = cal.point_order;
    (void)rk_tx_send(tx_frame, sizeof(tx_frame));
}

/* 夹爪状态帧：位置/错误/在线标志 */
static void rk_link_send_gripper_status(void)
{
    uint8_t tx_frame[RK_PROTOCOL_HEADER_SIZE + RK_GRIPPER_STATUS_PAYLOAD_SIZE +
                     RK_PROTOCOL_CRC_SIZE] = {0};
    uint8_t *payload;
    
    uint16_t pos = 0U;
    uint32_t age = 0U;
    uint8_t valid;
    uint8_t is_online = 0U;
    uint8_t err = 0U;
    uint8_t flags = 0U;
    servo_calibration_status_t cal;

    servo_get_status(&is_online, &err);
    valid = servo_get_position(&pos, &age);
    servo_calibration_get_status(&cal);
    if (is_online != 0U)
        flags |= 0x01U;
    if (valid != 0U)
        flags |= 0x02U;
    if (cal.active != 0U)
        flags |= 0x04U;
    if (cal.valid != 0U)
        flags |= 0x08U;
    if (cal.torque_enabled != 0U)
        flags |= 0x10U;

    tx_frame[0] = RK_PROTOCOL_SOF_0;
    tx_frame[1] = RK_PROTOCOL_SOF_1;
    tx_frame[2] = RK_PROTOCOL_VERSION;
    tx_frame[3] = RK_MSG_GRIPPER_STATUS;

    rk_protocol_write_u16(tx_frame + 6U, RK_GRIPPER_STATUS_PAYLOAD_SIZE);

    payload = tx_frame + RK_PROTOCOL_HEADER_SIZE;
    memset(payload, 0, RK_GRIPPER_STATUS_PAYLOAD_SIZE);
    rk_protocol_write_u16(payload + 0U, pos);
    payload[2] = err;
    payload[3] = flags;
    rk_protocol_write_u16(payload + 4U, (uint16_t)(age > 0xFFFFU ? 0xFFFFU : age));
    {
        uint16_t tx_n = 0U;
        uint16_t rx_n = 0U;
        servo_get_counters(&tx_n, &rx_n);
        rk_protocol_write_u16(payload + 6U, tx_n);
        rk_protocol_write_u16(payload + 8U, rx_n);
        rk_protocol_write_u32(payload + 10U, servo_get_baud());
        {
            uint16_t raw_n = 0U;
            uint8_t raw_last = 0U;
            servo_get_raw(&raw_n, &raw_last);
            rk_protocol_write_u16(payload + 14U, raw_n);
            payload[16] = raw_last;
            payload[17] = cal.captured_mask;
            /* [18..19]速度 [20..21]负载 [22]电压(0.1V) [23]温度 [24..25]电流mA
             * [26]错误状态 [27]移动标志 [28]数据年龄(10ms) [30]保留 */
            {
                servo_telemetry_t tel;

                memset(&tel, 0, sizeof(tel));
                (void)servo_get_telemetry(&tel);
                rk_protocol_write_u16(payload + 18U, (uint16_t)tel.speed);
                rk_protocol_write_u16(payload + 20U, (uint16_t)tel.load);
                payload[22] = tel.voltage;
                payload[23] = tel.temperature;
                rk_protocol_write_u16(payload + 24U, tel.current_ma);
                payload[26] = tel.err_status;
                payload[27] = tel.moving;
                /* [28..29] 控制循环最大周期(ms) [30..31] 最近周期(ms)：实时性诊断 */
                rk_protocol_write_u16(payload + 28U, chassis_get_loop_period_max_ms());
                {
                    int16_t rel = servo_get_rel_deg_x10();
                    uint16_t zraw = 0U;
                    (void)servo_get_zero(&zraw);
                    rk_protocol_write_u16(payload + 36U, (uint16_t)rel);
                    rk_protocol_write_u16(payload + 38U, zraw);
                }
                rk_protocol_write_u16(payload + 30U, chassis_get_loop_period_last_ms());
                /* [32]安全标志 [33]心跳丢失计数 [34]看门狗 [35]保留 */
                payload[32] = safety_get_flags();
                payload[33] = safety_get_miss_count();
                payload[34] = safety_is_wdg_enabled();
                payload[35] = (uint8_t)servo_get_zero(NULL);  /* 零点是否已设置 */
            }
        }
    }

    (void)rk_tx_send(tx_frame, (uint16_t)sizeof(tx_frame));
}

