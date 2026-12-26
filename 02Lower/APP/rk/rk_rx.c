#include "rk/rk_link.h"
#include "rk/rk_tx.h"
#include "arm/arm_control.h"
#include "FreeRTOS.h"
#include "task.h"

#include "config/config_app.h"
#include "main.h"
#include "rk/rk_protocol.h"
#include "nav/nav_track.h"
#include "system/uart_abort.h"
#include "ops/ops_link.h"
#include "servo/servo_bus.h"
#include "chassis/chassis_control.h"
#include "safety/safety_monitor.h"
#include "motor_bus/motor_bus_x42s.h"
#include "usart.h"
#include "cmsis_os.h"

#include <string.h>

/* UART4 = competition controller, USART1 = local PC debug port. Both carry
 * the same RK wire protocol but maintain independent parsers and sequences. */
#define RK_RX_DMA_SIZE 512U
#define RK_DMA_TRANSITION_MS \
    (RK_RX_DMA_SIZE * 10000U / RK_UART_BAUDRATE + 2U)
#define RK_RX_EVENT_FLAG 0x00000001U
#define RK_RX_RING_SIZE 1024U
#define NAV_INBOX_DEPTH 10U
#define NAV_OWNER_NONE 0xFFU

typedef struct
{
    uint8_t dma_buf[RK_RX_DMA_SIZE];
    volatile uint8_t dma_armed;
    uint16_t dma_last;

    uint8_t ring[RK_RX_RING_SIZE];
    uint32_t received_ms[RK_RX_RING_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t overruns;
    volatile uint8_t recover_pending;
    uart_abort_t abort_rx;

    uint8_t frame[RK_PROTOCOL_MAX_FRAME_SIZE];
    uint16_t frame_used;
    uint16_t frame_expected;
    uint32_t first_parser_byte_ms;
    uint32_t last_parser_byte_ms;

    uint8_t sequence_valid;
    uint16_t last_rx_sequence;
    uint32_t last_command_ms;
} rk_rx_channel_t;

static rk_rx_channel_t rx_ch[RK_LINK_SOURCE_COUNT];
static volatile uint32_t uart_errors[RK_LINK_SOURCE_COUNT];
static osThreadId_t link_rx_task_id;

static rk_velocity_command_t latest_command;
static uint8_t command_valid;
static uint8_t command_source = RK_LINK_SOURCE_PRIMARY;
static volatile uint32_t command_stream_generation;
static rk_link_stats_t link_stats;
static uint8_t chassis_motion_allowed, motion_fence_valid;
static uint8_t require_zero_after_nav_stop, nav_active;
static uint32_t motion_ready_ms;
static volatile uint32_t nav_epoch;
static uint32_t segment_epoch;

#define MOTION_OWNER_NONE 0xFFU
static uint8_t motion_owner = MOTION_OWNER_NONE;
static uint8_t nav_owner = NAV_OWNER_NONE;

static void start_uart_receive(uint8_t source);
static void recover_uart_receive(uint8_t source);

static UART_HandleTypeDef *source_uart(uint8_t source)
{
    return source == RK_LINK_SOURCE_DEBUG ? &huart1 : &huart4;
}

void rk_rx_task(void *argument)
{
    (void)argument;
    link_rx_task_id = osThreadGetId();
    for (;;)
    {
        (void)osThreadFlagsWait(RK_RX_EVENT_FLAG, osFlagsWaitAny, 20U);
        safety_beat(SAFETY_BEAT_RKRX);
        rk_link_poll();
    }
}

static uint8_t command_starts_motion(const rk_velocity_command_t *c)
{
    return c->enabled && !c->emergency_stop &&
           (c->vx_mm_s || c->vy_mm_s || c->yaw_mdeg_s);
}

static void invalidate_source(uint8_t source)
{
    ++command_stream_generation;
    if (command_valid && command_source == source)
        command_valid = 0U;
    if (motion_owner == source)
        motion_owner = MOTION_OWNER_NONE;
    if (nav_owner == source)
        ++nav_epoch;
}

void rk_link_set_chassis_motion_allowed(uint8_t allowed)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (chassis_motion_allowed != allowed) {
        chassis_motion_allowed = allowed;
        if (allowed) {
            motion_ready_ms = HAL_GetTick();
            motion_fence_valid = 1U;
        } else {
            ++command_stream_generation;
            ++nav_epoch;
            command_valid = 0U;
            motion_owner = MOTION_OWNER_NONE;
        }
    }
    __set_PRIMASK(irq);
}

void rk_link_set_nav_active(uint8_t active)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (nav_active != active) {
        uint8_t was_active = nav_active;
        nav_active = active;
        require_zero_after_nav_stop = 1U;
        command_valid = 0U;
        motion_owner = MOTION_OWNER_NONE;
        ++command_stream_generation;
        if (active) {
            /* Automatic motion owns the chassis while a route is running. */
            if (nav_owner == NAV_OWNER_NONE)
                nav_owner = RK_LINK_SOURCE_PRIMARY;
        } else if (was_active) {
            nav_owner = NAV_OWNER_NONE;
        }
    }
    __set_PRIMASK(irq);
}

static uint8_t source_commands_live(uint8_t source, uint32_t now)
{
    const rk_rx_channel_t *ch = &rx_ch[source];
    return command_valid && command_source == source &&
           (uint32_t)(now - ch->last_command_ms) <= RK_LINK_TIMEOUT_MS;
}

/* Reject motion frames that could have been on the wire before the latest
 * motor-ready transition. The timestamp remains per UART source. */
static uint8_t motion_frame_allowed(uint8_t source)
{
    uint32_t now = HAL_GetTick();
    const rk_rx_channel_t *ch = &rx_ch[source];
    if (!chassis_motion_allowed || ch->recover_pending ||
        (uint32_t)(now - ch->first_parser_byte_ms) > RK_LINK_TIMEOUT_MS)
        return 0U;
    if (motion_fence_valid &&
        (uint32_t)(now - motion_ready_ms) >
            RK_LINK_TIMEOUT_MS + RK_DMA_TRANSITION_MS)
        motion_fence_valid = 0U;
    return !motion_fence_valid ||
           (int32_t)(ch->first_parser_byte_ms - motion_ready_ms) >
               (int32_t)RK_DMA_TRANSITION_MS;
}

static struct {
    uint32_t epoch, received_ms;
    uint16_t seq, len;
    uint8_t op, source, data[RK_PROTOCOL_MAX_PAYLOAD];
} nav_inbox[NAV_INBOX_DEPTH];
static volatile uint8_t nav_head, nav_tail;

static uint8_t claim_nav_source(uint8_t source, uint8_t op)
{
    if (op == NAV_CMD_STOP || op == NAV_CMD_ESTOP)
        return 1U;
    if (nav_owner == NAV_OWNER_NONE) {
        nav_owner = source;
        return 1U;
    }
    return nav_owner == source;
}

static void enqueue_nav(uint8_t source, uint8_t op, uint16_t seq,
                        const uint8_t *p, uint16_t len)
{
    uint32_t irq = __get_PRIMASK();
    uint8_t code = NAV_OK;
    __disable_irq();
    if (op == NAV_CMD_STOP || op == NAV_CMD_ESTOP) {
        if (len != 0U) {
            code = NAV_BAD_PACKET;
        } else {
            ++nav_epoch;
            ++command_stream_generation;
            command_valid = 0U;
            motion_owner = MOTION_OWNER_NONE;
            nav_owner = NAV_OWNER_NONE;
            require_zero_after_nav_stop = 1U;
            if (op == NAV_CMD_ESTOP)
                safety_request_estop(0U);
            else
                chassis_post_stop(0U);
        }
    } else if (!claim_nav_source(source, op)) {
        code = NAV_BUSY;
    } else {
        uint8_t next = (uint8_t)((nav_head + 1U) % NAV_INBOX_DEPTH);
        if (next == nav_tail)
            code = NAV_BUSY;
        else if ((op == NAV_CMD_START || op == ROUTE_BEGIN || op == ROUTE_START) &&
                 !motion_frame_allowed(source))
            code = NAV_INHIBITED;
        else {
            nav_inbox[nav_head].op = op;
            nav_inbox[nav_head].source = source;
            nav_inbox[nav_head].seq = seq;
            nav_inbox[nav_head].len = len;
            nav_inbox[nav_head].epoch = nav_epoch;
            nav_inbox[nav_head].received_ms =
                rx_ch[source].last_parser_byte_ms;
            memcpy(nav_inbox[nav_head].data, p, len);
            nav_head = next;
        }
    }
    __set_PRIMASK(irq);
    if (op == NAV_CMD_STOP || op == NAV_CMD_ESTOP || code != NAV_OK)
        rk_tx_nav_ack_from(source, seq, op, code);
}

void rk_link_service_nav(uint8_t stationary, uint8_t allow_start,
                         uint32_t now)
{
    for (uint8_t budget = 0U;
         budget < 8U && nav_tail != nav_head; ++budget) {
        uint8_t i = nav_tail;
        uint8_t op = nav_inbox[i].op;
        uint8_t source = nav_inbox[i].source;
        uint16_t seq = nav_inbox[i].seq;
        uint8_t code;
        if (op == NAV_CMD_START || op == NAV_CMD_ALIGN) {
            uint32_t irq = __get_PRIMASK();
            __disable_irq();
            uint8_t fresh =
                !rx_ch[source].recover_pending &&
                nav_inbox[i].epoch == nav_epoch &&
                (uint32_t)(HAL_GetTick() - nav_inbox[i].received_ms) <=
                    RK_LINK_TIMEOUT_MS;
            if (!fresh ||
                (op == NAV_CMD_START &&
                 (!allow_start || !stationary || !chassis_motion_allowed))) {
                code = NAV_INHIBITED;
            } else {
                code = nav_track_command(
                    op, nav_inbox[i].data, nav_inbox[i].len,
                    now, stationary);
                if (op == NAV_CMD_START && code == NAV_OK) {
                    allow_start = 0U;
                    nav_owner = source;
                    rk_link_set_nav_active(1U);
                }
            }
            __set_PRIMASK(irq);
        } else if (nav_owner == source &&
                   nav_inbox[i].epoch == nav_epoch &&
                   !rx_ch[source].recover_pending) {
            code = nav_track_command(
                op, nav_inbox[i].data, nav_inbox[i].len,
                now, stationary);
        } else {
            code = NAV_INHIBITED;
        }
        nav_tail = (uint8_t)((i + 1U) % NAV_INBOX_DEPTH);
        if (code != NAV_OK &&
            (op == NAV_CMD_ALIGN || op == NAV_CMD_COMMIT ||
             op == NAV_CMD_START) && !nav_active)
            nav_owner = NAV_OWNER_NONE;
        rk_tx_nav_ack_from(source, seq, op, code);
    }
}

/* Production S2 consumes only typed motion segments. The separate sampled
 * route service above is retained for the legacy host test fixture. */
uint8_t rk_link_segments_current(void)
{
    return nav_active && segment_epoch==nav_epoch &&
           nav_owner==RK_LINK_SOURCE_PRIMARY && !rx_ch[RK_LINK_SOURCE_PRIMARY].recover_pending;
}

void rk_link_service_segments(uint8_t stationary, uint8_t allowed)
{
    if (segment_route_busy() && (!allowed || !rk_link_segments_current()))
        segment_route_cancel(NAV_INHIBITED);
    rk_link_set_nav_active(segment_route_busy());
    for (uint8_t budget=0; budget<8U && nav_tail!=nav_head; ++budget) {
        uint8_t i=nav_tail, op=nav_inbox[i].op, source=nav_inbox[i].source;
        uint32_t epoch=nav_inbox[i].epoch, received=nav_inbox[i].received_ms;
        uint8_t code=NAV_INHIBITED;
        uint32_t now=HAL_GetTick();
        uint8_t valid=allowed && source==RK_LINK_SOURCE_PRIMARY &&
            op>=ROUTE_BEGIN && op<=ROUTE_PULSE && epoch==nav_epoch &&
            !rx_ch[source].recover_pending && now-received<=RK_LINK_TIMEOUT_MS;
        if (valid && op==ROUTE_PULSE && !segment_route_busy() && stationary &&
            epoch==segment_epoch && nav_inbox[i].len==4U) {
            /* The RK pulses until it receives DONE. An in-flight heartbeat
             * for that exact completed route is a no-op, never a new lease.
             * Leave the terminal snapshot and its original tick untouched. */
            route_report_t done;
            segment_route_snapshot(&done);
            if (done.state==NAV_DONE && now-done.tick<=1000U &&
                done.token==rk_protocol_read_u32(nav_inbox[i].data))
                code=NAV_OK;
        } else if (valid && (op==ROUTE_BEGIN || rk_link_segments_current())) {
            code=segment_route_command(op,nav_inbox[i].data,nav_inbox[i].len,received,stationary);
            if (op==ROUTE_BEGIN && code==NAV_OK) {
                segment_epoch=epoch;
                rk_link_set_nav_active(1U);
            }
            if (segment_route_busy() && !rk_link_segments_current())
                segment_route_cancel(NAV_INHIBITED);
        }
        if (!segment_route_busy()) {
            rk_link_set_nav_active(0U);
            nav_owner=NAV_OWNER_NONE;
        }
        if (code!=NAV_OK)
            rk_tx_nav_ack_from(source,nav_inbox[i].seq,op,code);
        nav_tail=(uint8_t)((i+1U)%NAV_INBOX_DEPTH);
    }
}

static uint16_t ring_next(uint16_t index)
{
    return (uint16_t)((index + 1U) % RK_RX_RING_SIZE);
}

static void start_uart_receive(uint8_t source)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    UART_HandleTypeDef *uart = source_uart(source);
    ch->dma_last = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(
            uart, ch->dma_buf, RK_RX_DMA_SIZE) != HAL_OK) {
        if (ch->recover_pending == 0U)
            invalidate_source(source);
        ch->recover_pending = 1U;
        ch->dma_armed = 0U;
    } else {
        ch->dma_armed = 1U;
    }
}

static void recover_uart_receive(uint8_t source)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    UART_HandleTypeDef *uart = source_uart(source);
    if (ch->recover_pending == 0U)
        return;
    if (uart_abort_step(&ch->abort_rx, uart, HAL_UART_AbortReceive_IT,
                        HAL_GetTick(), RK_FRAME_TIMEOUT_MS) == HAL_OK) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        ch->tail = ch->head;
        ch->frame_used = 0U;
        ch->frame_expected = 0U;
        ch->dma_armed = 0U;
        __HAL_UART_CLEAR_OREFLAG(uart);
        ch->recover_pending = 0U;
        __set_PRIMASK(irq);
        start_uart_receive(source);
    }
}

static void parser_reset(uint8_t source)
{
    rx_ch[source].frame_used = 0U;
    rx_ch[source].frame_expected = 0U;
}

/* Called with interrupts disabled. Sequence sessions are independent. */
static uint8_t accept_sequence(uint8_t source, uint16_t sequence,
                               uint32_t received_ms)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    uint16_t delta;
    if ((uint32_t)(HAL_GetTick() - received_ms) > RK_LINK_TIMEOUT_MS) {
        link_stats.stale_frames++;
        return 0U;
    }
    if (ch->recover_pending != 0U)
        return 0U;
    if (ch->sequence_valid != 0U &&
        (uint32_t)(received_ms - ch->last_command_ms) >
            RK_LINK_TIMEOUT_MS) {
        ch->sequence_valid = 0U;
        invalidate_source(source);
    }
    if (ch->sequence_valid != 0U) {
        delta = (uint16_t)(sequence - ch->last_rx_sequence);
        if (delta == 0U) {
            link_stats.duplicate_frames++;
            return 0U;
        }
        if (delta >= 0x8000U) {
            link_stats.stale_frames++;
            return 0U;
        }
        link_stats.missing_frames += (uint32_t)delta - 1U;
    }
    return 1U;
}

static void record_sequence(uint8_t source, uint16_t sequence)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    ch->last_rx_sequence = sequence;
    ch->sequence_valid = 1U;
}

static void publish_command(rk_velocity_command_t *candidate,
                            uint8_t source, uint32_t received_ms)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    candidate->stream_generation = command_stream_generation;
    latest_command = *candidate;
    command_source = source;
    motion_owner = command_starts_motion(candidate) ? source : MOTION_OWNER_NONE;
    record_sequence(source, candidate->sequence);
    command_valid = 1U;
    ch->last_command_ms = received_ms;
}

static void accept_velocity(uint8_t source, const uint8_t *p,
                            uint16_t sequence)
{
    uint8_t flags = p[12];
    rk_velocity_command_t c = {0};
    if ((flags & ~(RK_CMD_FLAG_ENABLE | RK_CMD_FLAG_EMERGENCY_STOP)) ||
        p[15]) {
        ++link_stats.bad_frames;
        return;
    }
    c.enabled = (flags & RK_CMD_FLAG_ENABLE) != 0U;
    c.emergency_stop =
        (flags & RK_CMD_FLAG_EMERGENCY_STOP) != 0U;
    c.vx_mm_s = rk_protocol_read_i32(p);
    c.vy_mm_s = rk_protocol_read_i32(p + 4U);
    c.yaw_mdeg_s = rk_protocol_read_i32(p + 8U);
    c.sequence = sequence;

    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (!accept_sequence(source, sequence,
                         rx_ch[source].last_parser_byte_ms)) {
        __set_PRIMASK(irq);
        return;
    }
    if (!c.enabled || c.emergency_stop) {
        uint8_t can_stop =
            !command_valid || command_source == source ||
            c.emergency_stop;
        if (can_stop) {
            if (nav_active || nav_owner!=NAV_OWNER_NONE || command_valid ||
                (c.emergency_stop &&
                 !latest_command.emergency_stop)) {
                ++nav_epoch;
                ++command_stream_generation;
                if (c.emergency_stop)
                    safety_request_estop(0U);
                else
                    chassis_post_stop(0U);
            }
            require_zero_after_nav_stop = 0U;
            command_valid = 0U;
            motion_owner = MOTION_OWNER_NONE;
            record_sequence(source, sequence);
        }
        __set_PRIMASK(irq);
        return;
    }

    if (nav_active || (motion_owner != MOTION_OWNER_NONE && motion_owner != source &&
        source_commands_live(motion_owner, HAL_GetTick()))) {
        __set_PRIMASK(irq);
        return;
    }
    if (command_starts_motion(&c) &&
        (!motion_frame_allowed(source) || require_zero_after_nav_stop ||
         c.vx_mm_s < -1000 || c.vx_mm_s > 1000 ||
         c.vy_mm_s < -600 || c.vy_mm_s > 600 ||
         c.yaw_mdeg_s < -183347 || c.yaw_mdeg_s > 183347)) {
        __set_PRIMASK(irq);
        return;
    }
    if (!command_starts_motion(&c)) require_zero_after_nav_stop = 0U;
    publish_command(&c, source,
                    rx_ch[source].last_parser_byte_ms);
    __set_PRIMASK(irq);
}

static void process_frame(uint8_t source)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    uint16_t payload_length =
        rk_protocol_read_u16(ch->frame + 6U);
    uint16_t received_crc =
        rk_protocol_read_u16(ch->frame + 8U + payload_length);
    uint16_t calculated_crc =
        rk_protocol_crc16(ch->frame + 2U,
                          (size_t)(6U + payload_length));
    uint16_t sequence = rk_protocol_read_u16(ch->frame + 4U);
    const uint8_t *payload = ch->frame + RK_PROTOCOL_HEADER_SIZE;

    if (ch->frame[2] != RK_PROTOCOL_VERSION ||
        received_crc != calculated_crc) {
        link_stats.bad_frames++;
        return;
    }

    link_stats.valid_frames++;
    if (ch->frame[3] == RK_MSG_CMD_VELOCITY &&
        payload_length == RK_CMD_VELOCITY_PAYLOAD_SIZE) {
        accept_velocity(source, payload, sequence);
    } else if (ch->frame[3] == RK_MSG_SERVICE_RESET &&
               payload_length == 2U &&
               payload[0] == 0x5AU && payload[1] == 0xA5U) {
        rk_tx_nav_ack_from(
            source, sequence, ch->frame[3],
            chassis_request_service_reset() ? NAV_OK : NAV_BUSY);
    } else if (ch->frame[3]>=ROUTE_BEGIN && ch->frame[3]<=ROUTE_PULSE) {
        uint32_t irq=__get_PRIMASK();
        __disable_irq();
        if (source==RK_LINK_SOURCE_PRIMARY && motion_owner==MOTION_OWNER_NONE &&
            accept_sequence(source,sequence,ch->last_parser_byte_ms)) {
            record_sequence(source,sequence);
            ch->last_command_ms=ch->last_parser_byte_ms;
            enqueue_nav(source,ch->frame[3],sequence,payload,payload_length);
        }
        __set_PRIMASK(irq);
    } else if ((ch->frame[3] >= NAV_CMD_ALIGN &&
                ch->frame[3] <= NAV_CMD_STOP) ||
               ch->frame[3] == NAV_CMD_ESTOP) {
        if (nav_active && ch->frame[3]<NAV_CMD_STOP)
            rk_tx_nav_ack_from(source,sequence,ch->frame[3],NAV_BUSY);
        else
            enqueue_nav(source, ch->frame[3], sequence,payload,payload_length);
    } else if (ch->frame[3] == RK_MSG_OPS_CMD &&
               payload_length > 0U &&
               payload_length <= RK_OPS_CMD_MAX) {
        uint32_t irq = __get_PRIMASK();
        if (nav_active) {
            __set_PRIMASK(irq);
            return;
        }
        (void)ops_link_queue_command(
            (const char *)payload, (uint8_t)payload_length);
        __disable_irq();
        record_sequence(source, sequence);
        __set_PRIMASK(irq);
    } else if (ch->frame[3] == RK_MSG_ARM_CMD &&
               payload_length == RK_ARM_CMD_PAYLOAD_SIZE) {
        uint32_t irq = __get_PRIMASK();
        if (payload[0] == 16U || payload[0] == 17U) {
            int16_t rpm =
                (int16_t)(rk_protocol_read_i32(payload + 4U) / 10);
            __disable_irq();
            if (rpm == 0 ||
                (!nav_active && motion_frame_allowed(source))) {
                if (payload[0] == 16U)
                    chassis_request_wheel_debug(payload[1], rpm);
                else
                    chassis_request_all_wheels_debug(rpm);
            }
            __set_PRIMASK(irq);
        } else if (payload[0] == 18U) {
            int32_t milli = rk_protocol_read_i32(payload + 4U);
            if (!nav_active && chassis_is_safe_stopped()) {
                ++nav_epoch;
                ops_link_set_position_scale(
                    (float)milli / 1000.0f);
            }
        } else if (payload[0] == 15U) {
            chassis_request_motor_reinit();
        } else if (payload[0] == 19U) {
            static const uint8_t wheels[CHASSIS_MOTOR_COUNT] = {
                CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
                CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
            };
            uint8_t ok = 1U;
            for (uint8_t i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
                if (motor_bus_x42s_clear_position(wheels[i]) != HAL_OK)
                    ok = 0U;
            rk_tx_nav_ack_from(source, sequence, ch->frame[3],
                               ok ? NAV_OK : NAV_BUSY);
        } else if (payload[0] == RK_ARM_OP_GRIPPER_ZERO) {
            servo_set_zero_now();
        } else if (payload[0] == RK_ARM_OP_GRIPPER_BAUD) {
            servo_set_baud_fast(rk_protocol_read_u32(payload + 4U));
        } else if (payload[0] == RK_ARM_OP_GRIPPER_SET) {
            servo_set_id(payload[4]);
            servo_set_baud_fast(rk_protocol_read_u32(payload + 5U));
            servo_reset_counters();
        } else if (payload[0] == RK_ARM_OP_GRIPPER) {
            int32_t gpos = rk_protocol_read_i32(payload + 4U);
            if (gpos < 0)
                gpos = 0;
            if (gpos > (int32_t)SERVO_POS_MAX)
                gpos = (int32_t)SERVO_POS_MAX;
            servo_set_torque(1U);
            (void)servo_set_position(
                (uint16_t)gpos, rk_protocol_read_u16(payload + 8U), 0U);
        } else if (payload[0] == RK_ARM_OP_TRAY_SERVO) {
            uint8_t sid = (payload[1] == 0U) ? (uint8_t)SERVO_TRAY_ID : payload[1];
            int32_t tpos = rk_protocol_read_i32(payload + 4U);
            if (tpos < 0)
                tpos = 0;
            if (tpos > (int32_t)SERVO_POS_MAX)
                tpos = (int32_t)SERVO_POS_MAX;
            (void)servo_set_aux_position(
                sid, (uint16_t)tpos, rk_protocol_read_u16(payload + 8U), 0U);
        } else if (payload[0] == RK_ARM_OP_GRIPPER_APPLY) {
            (void)servo_calibration_apply(
                payload[1], rk_protocol_read_u16(payload + 8U));
        } else if (payload[0] == RK_ARM_OP_GRIPPER_CAL_ENTER) {
            if (!nav_active)
                servo_calibration_enter();
            else
                servo_calibration_reject(SERVO_CAL_ERROR_MODE);
        } else if (payload[0] == RK_ARM_OP_GRIPPER_CAL_EXIT) {
            servo_calibration_exit();
        } else if (payload[0] == RK_ARM_OP_GRIPPER_CAL_CAPTURE) {
            (void)servo_calibration_capture(payload[1]);
        } else if (payload[0] == RK_ARM_OP_GRIPPER_CAL_SET_POINTS) {
            (void)servo_calibration_set_points(
                payload[1],
                rk_protocol_read_u16(payload + 4U),
                rk_protocol_read_u16(payload + 6U),
                rk_protocol_read_u16(payload + 8U));
        } else if (payload[0] == RK_ARM_OP_GRIPPER_CAL_CLEAR) {
            servo_calibration_clear();
        } else if (payload[0] == RK_ARM_OP_GRIPPER_TORQUE) {
            servo_calibration_status_t cal;
            servo_calibration_get_status(&cal);
            if (cal.active != 0U) {
                if (payload[1] == 2U)
                    servo_calibrate_midpoint();
                else
                    servo_set_torque(payload[1] != 0U);
            } else {
                servo_calibration_reject(SERVO_CAL_ERROR_MODE);
            }
        } else {
            arm_command(payload[0], payload[1],
                        rk_protocol_read_i32(payload + 4U),
                        rk_protocol_read_u16(payload + 8U),
                        rk_protocol_read_u16(payload + 10U));
        }
        __disable_irq();
        record_sequence(source, sequence);
        __set_PRIMASK(irq);
    } else if (ch->frame[3] == RK_MSG_ARM_MULTI &&
               payload_length >= 4U &&
               payload_length ==
                   (uint16_t)(4U +
                       payload[1] * RK_ARM_MULTI_ENTRY_SIZE) &&
               payload_length <= RK_ARM_MULTI_PAYLOAD_SIZE) {
        uint8_t cnt = payload[1];
        if (cnt == 0U || cnt > ARM_MULTI_MAX_AXES) {
            link_stats.bad_frames++;
        } else {
            arm_multi_cmd_t cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.count = cnt;
            for (uint8_t k = 0U; k < cnt; ++k) {
                const uint8_t *e =
                    payload + 4U +
                    (uint16_t)k * RK_ARM_MULTI_ENTRY_SIZE;
                cmd.item[k].axis = e[0];
                cmd.item[k].target_0p01mm =
                    rk_protocol_read_i32(e + 2U);
                cmd.item[k].speed_0p1mm_s =
                    rk_protocol_read_u16(e + 6U);
                cmd.item[k].accel_mm_s2 =
                    rk_protocol_read_u16(e + 8U);
            }
            uint32_t irq = __get_PRIMASK();
            arm_command_multi(&cmd);
            __disable_irq();
            record_sequence(source, sequence);
            __set_PRIMASK(irq);
        }
    } else {
        link_stats.bad_frames++;
    }
}

static void parser_feed(uint8_t source, uint8_t byte, uint32_t now_ms)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    if (ch->frame_used != 0U &&
        (uint32_t)(now_ms - ch->last_parser_byte_ms) >
            RK_FRAME_TIMEOUT_MS)
        parser_reset(source);
    ch->last_parser_byte_ms = now_ms;

    if (ch->frame_used == 0U) {
        if (byte == RK_PROTOCOL_SOF_0) {
            ch->first_parser_byte_ms = now_ms;
            ch->frame[ch->frame_used++] = byte;
        }
        return;
    }
    if (ch->frame_used == 1U) {
        if (byte == RK_PROTOCOL_SOF_1)
            ch->frame[ch->frame_used++] = byte;
        else if (byte == RK_PROTOCOL_SOF_0)
            ch->first_parser_byte_ms = now_ms;
        else
            parser_reset(source);
        return;
    }

    ch->frame[ch->frame_used++] = byte;
    if (ch->frame_used == RK_PROTOCOL_HEADER_SIZE) {
        uint16_t payload_length =
            rk_protocol_read_u16(ch->frame + 6U);
        if (payload_length > RK_PROTOCOL_MAX_PAYLOAD) {
            link_stats.bad_frames++;
            parser_reset(source);
            return;
        }
        ch->frame_expected =
            (uint16_t)(RK_PROTOCOL_HEADER_SIZE + payload_length +
                       RK_PROTOCOL_CRC_SIZE);
    }
    if (ch->frame_expected != 0U &&
        ch->frame_used == ch->frame_expected) {
        process_frame(source);
        parser_reset(source);
    }
}

void rk_link_init(void)
{
    memset(rx_ch, 0, sizeof(rx_ch));
    memset((void *)uart_errors, 0, sizeof(uart_errors));
    command_valid = 0U;
    command_source = RK_LINK_SOURCE_PRIMARY;
    command_stream_generation = 0U;
    chassis_motion_allowed = motion_fence_valid =
        require_zero_after_nav_stop = nav_active = 0U;
    motion_owner = MOTION_OWNER_NONE;
    nav_owner = NAV_OWNER_NONE;
    memset(&latest_command, 0, sizeof(latest_command));
    memset(&link_stats, 0, sizeof(link_stats));
    nav_head = nav_tail = 0U;
    nav_epoch = 0U;
    start_uart_receive(RK_LINK_SOURCE_PRIMARY);
    start_uart_receive(RK_LINK_SOURCE_DEBUG);
}

static void capture_dma(uint8_t source)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    UART_HandleTypeDef *uart = source_uart(source);
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint16_t pos =
        (uint16_t)((RK_RX_DMA_SIZE -
                    __HAL_DMA_GET_COUNTER(uart->hdmarx)) %
                   RK_RX_DMA_SIZE);
    uint32_t stamp = HAL_GetTick();
    while (!ch->recover_pending && ch->dma_last != pos) {
        uint16_t next = ring_next(ch->head);
        if (next == ch->tail) {
            ++ch->overruns;
            ch->recover_pending = 1U;
            invalidate_source(source);
            break;
        }
        ch->ring[ch->head] = ch->dma_buf[ch->dma_last];
        ch->received_ms[ch->head] = stamp;
        ch->head = next;
        ch->dma_last =
            (uint16_t)((ch->dma_last + 1U) % RK_RX_DMA_SIZE);
    }
    __set_PRIMASK(irq);
    if (link_rx_task_id != NULL)
        (void)osThreadFlagsSet(link_rx_task_id, RK_RX_EVENT_FLAG);
}

void rk_link_uart_rx_event(uint16_t size)
{
    (void)size;
    capture_dma(RK_LINK_SOURCE_PRIMARY);
}

void rk_link_debug_uart_rx_event(uint16_t size)
{
    (void)size;
    capture_dma(RK_LINK_SOURCE_DEBUG);
}

static void handle_uart_error(uint8_t source)
{
    rk_rx_channel_t *ch = &rx_ch[source];
    ++uart_errors[source];
    ch->recover_pending = 1U;
    if (source == RK_LINK_SOURCE_PRIMARY || nav_owner == source)
        ++nav_epoch;
    if (link_rx_task_id != NULL)
        (void)osThreadFlagsSet(link_rx_task_id, RK_RX_EVENT_FLAG);
}

void rk_link_uart_error(void)
{
    handle_uart_error(RK_LINK_SOURCE_PRIMARY);
}

void rk_link_debug_uart_error(void)
{
    handle_uart_error(RK_LINK_SOURCE_DEBUG);
}

void rk_link_rx_aborted(uint8_t source)
{
    rx_ch[source].abort_rx.completed = 1U;
    if (link_rx_task_id != NULL)
        (void)osThreadFlagsSet(link_rx_task_id, RK_RX_EVENT_FLAG);
}

void rk_link_poll(void)
{
    recover_uart_receive(RK_LINK_SOURCE_PRIMARY);
    recover_uart_receive(RK_LINK_SOURCE_DEBUG);
    for (uint8_t source = 0U;
         source < RK_LINK_SOURCE_COUNT; ++source) {
        rk_rx_channel_t *ch = &rx_ch[source];
        uint16_t end = ch->head;
        while (!ch->recover_pending && ch->tail != end) {
            uint32_t received_ms;
            uint32_t irq = __get_PRIMASK();
            uint8_t byte;
            __disable_irq();
            byte = ch->ring[ch->tail];
            received_ms = ch->received_ms[ch->tail];
            ch->tail = ring_next(ch->tail);
            __set_PRIMASK(irq);
            parser_feed(source, byte, received_ms);
        }
    }
}

static uint8_t rk_link_is_alive(uint32_t now_ms)
{
    if (!command_valid || command_source >= RK_LINK_SOURCE_COUNT)
        return 0U;
    now_ms = HAL_GetTick();
    return source_commands_live(command_source, now_ms);
}

uint8_t rk_link_command_current(uint32_t generation)
{
    uint32_t irq = __get_PRIMASK();
    uint8_t ok;
    __disable_irq();
    ok = generation == command_stream_generation &&
         rk_link_is_alive(HAL_GetTick());
    __set_PRIMASK(irq);
    return ok;
}

uint8_t rk_link_get_command(rk_velocity_command_t *command,
                            uint32_t now_ms)
{
    uint8_t valid;
    uint32_t irq;
    if (command == NULL)
        return 0U;
    irq = __get_PRIMASK();
    __disable_irq();
    valid = rk_link_is_alive(now_ms);
    if (valid)
        *command = latest_command;
    __set_PRIMASK(irq);
    return valid;
}

void rk_link_get_stats(rk_link_stats_t *stats)
{
    if (stats == NULL)
        return;
    *stats = link_stats;
    stats->rx_overruns =
        rx_ch[RK_LINK_SOURCE_PRIMARY].overruns +
        rx_ch[RK_LINK_SOURCE_DEBUG].overruns;
    stats->uart_errors =
        uart_errors[RK_LINK_SOURCE_PRIMARY] +
        uart_errors[RK_LINK_SOURCE_DEBUG];
    stats->tx_errors = rk_tx_error_count();
}

uint16_t rk_rx_last_sequence(void)
{
    const rk_rx_channel_t *ch =
        &rx_ch[RK_LINK_SOURCE_PRIMARY];
    return ch->sequence_valid ? ch->last_rx_sequence : 0xFFFFU;
}

void rk_rx_sequence_snapshot(uint16_t *primary, uint16_t *debug)
{
    const rk_rx_channel_t *p = &rx_ch[RK_LINK_SOURCE_PRIMARY];
    const rk_rx_channel_t *d = &rx_ch[RK_LINK_SOURCE_DEBUG];
    if (primary != NULL)
        *primary = p->sequence_valid ? p->last_rx_sequence : 0xFFFFU;
    if (debug != NULL)
        *debug = d->sequence_valid ? d->last_rx_sequence : 0xFFFFU;
}

void rk_rx_owner_snapshot(uint8_t *motion_source, uint8_t *nav_source)
{
    if (motion_source != NULL)
        *motion_source =
            (command_valid &&
             source_commands_live(command_source, HAL_GetTick()))
                ? command_source : 0xFFU;
    if (nav_source != NULL)
        *nav_source = nav_owner;
}

uint8_t rk_rx_dma_flags(void)
{
    const rk_rx_channel_t *p =
        &rx_ch[RK_LINK_SOURCE_PRIMARY];
    const rk_rx_channel_t *d =
        &rx_ch[RK_LINK_SOURCE_DEBUG];
    return (uint8_t)(
        (p->dma_armed ? 0x01U : 0U) |
        (p->recover_pending ? 0x02U : 0U) |
        (d->dma_armed ? 0x04U : 0U) |
        (d->recover_pending ? 0x08U : 0U));
}
