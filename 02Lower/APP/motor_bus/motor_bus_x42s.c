#include "motor_bus/motor_bus_x42s.h"
#include "motor_bus/motor_bus_chassis.h"
#include "safety/safety_monitor.h"
#include "config/config_app.h"
#include "cmsis_os2.h"
#include "usart.h"
#include <string.h>
#include "motor_bus/motor_bus_frames.h"
#include "motor_bus/motor_bus_ack.h"

#define MOTOR_BUS_MAX_FRAME_SIZE 20U
#define MOTOR_BUS_TX_DONE_FLAG (1U << 0)
#define MOTOR_BUS_RX_EVENT_FLAG (1U << 1)
#define MOTOR_BUS_RX_RETRY_MS 10U
#define MOTOR_BUS_RX_RING_SIZE 256U

static volatile uint32_t tx_completed;
static volatile uint32_t tx_failed;
static volatile uint32_t queue_full;
static volatile uint32_t stale_motion;
static volatile uint32_t optional_ack_misses;
static volatile uint16_t fd_sent_count;   /* 成功发出的位置帧数 */
static volatile uint16_t clear_sent_count;/* 成功发出的清零命令数 */
static volatile uint8_t transport_fault;
static volatile uint32_t motion_blocked_mask;
static volatile int16_t actual_rpm_x10[CHASSIS_MOTOR_COUNT];
static volatile uint16_t actual_valid_mask;
static volatile uint8_t feedback_enabled;
/* ============ 异步读取：按地址缓存 + 待查询请求 ============
 * 约定：只有 X42S 总线任务写缓存/清请求位，其他任务只读缓存或置请求位。
 * 这样 chassis/arm 控制任务完全不阻塞在总线上。 */
#define MOTOR_BUS_CACHE_ADDR_MAX 31U

typedef struct
{
    volatile int32_t position;      /* 0.1°，X 固件 0x36 */
    volatile uint32_t position_ms;
    volatile uint8_t position_valid;
    volatile uint8_t status_flags;  /* 0x3A：bit0 使能 / bit1 到位 */
    volatile uint32_t status_ms;
    volatile uint8_t status_valid;
    volatile uint8_t clear_seq;     /* 0x0A 清零命令应答计数 */
    volatile uint8_t clear_status;  /* 0x0A 应答里的状态字节（02 成功） */
    volatile int16_t rpm_x10;       /* 0x35 实测转速（0.1RPM） */
    volatile uint32_t rpm_ms;       /* 0x35 应答时刻 */
    volatile uint8_t rpm_valid;
} motor_bus_x42s_axis_cache_t;

static motor_bus_x42s_axis_cache_t axis_cache[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static volatile uint32_t pending_position_mask;
static volatile uint32_t pending_status_mask;

typedef struct {
    uint8_t data[MOTOR_BUS_MAX_FRAME_SIZE];
    uint16_t length;
    uint32_t queued_ms;
} motor_bus_x42s_tx_item_t;

static osMessageQueueId_t tx_queue;
static osThreadId_t tx_task_id;
static volatile uint8_t tx_error;
static volatile uint8_t tx_active;
static motor_bus_quiet_t quiet[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
/* DMA writes a circular buffer. ISR copies increments and the bus task parses. */
static uint8_t rx_dma_buf[MOTOR_BUS_RX_DMA_SIZE];
static uint16_t rx_dma_last;
static volatile uint8_t rx_dma_armed, rx_restart_req;
static uint32_t rx_retry_ms;
static uint8_t rx_ring[MOTOR_BUS_RX_RING_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static uint8_t feedback_index;
static uint32_t next_query_ms, next_rpm_ms;
static volatile uint8_t rx_expect_reply;  /* 已发查询，等待回帧期间不再发命令 */
static volatile uint8_t expect_reply_ctrl; /* 1=当前等待的是控制帧回帧（不参与离线计数） */
static uint32_t reply_deadline_ms;
static uint8_t rx_frame_used;
static uint8_t matched_control_ok;
/* 离线退避：连续多次无响应的地址降频探测，避免空地址把总线任务时间耗在超时上 */
static uint8_t addr_timeout_count[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static uint8_t motion_fail_count[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static uint32_t addr_offline_until_ms[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static volatile uint16_t query_sent_count;
static volatile uint16_t query_timeout_count;
/* 回帧延迟统计（DWT 周期计数，用于设定 MOTOR_BUS_REPLY_TIMEOUT_MS） */
static uint8_t query_out_addr;
static uint8_t query_out_func;
static uint32_t query_sent_cycles;
static volatile uint32_t reply_latency_max_us;
/* Dedicated storage remains valid even if a DMA abort itself fails. */
static uint8_t dma_frame[MOTOR_BUS_MAX_FRAME_SIZE];
static uint32_t last_tx_cycles;
static uint8_t needs_gap;

static const uint8_t feedback_addresses[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
};

#define CHASSIS_MOTION_BLOCK_MASK \
    ((1UL << CHASSIS_MOTOR_ADDR_0) | (1UL << CHASSIS_MOTOR_ADDR_1) | \
     (1UL << CHASSIS_MOTOR_ADDR_2) | (1UL << CHASSIS_MOTOR_ADDR_3))

static uint8_t is_motion_command(uint8_t command)
{
    return command == X42S_VELOCITY || command == X42S_TRAJECTORY_POSITION;
}

static uint8_t address_motion_blocked(uint8_t address)
{
    /* Chassis control sends periodic corrected speeds and must never be
     * silently latched off by an old arm-bus recovery policy.  Persistent
     * UART transport faults are still reported separately. */
    return address > 4U && address <= MOTOR_BUS_CACHE_ADDR_MAX &&
           (motion_blocked_mask & (1UL << address)) != 0U;
}

static void set_address_motion_blocked(uint8_t address)
{
    if (address <= MOTOR_BUS_CACHE_ADDR_MAX)
        motion_blocked_mask |= (1UL << address);
}

static void clear_address_motion_blocked(uint8_t address)
{
    if (address <= MOTOR_BUS_CACHE_ADDR_MAX)
        motion_blocked_mask &= ~(1UL << address);
}

uint8_t motor_bus_x42s_chassis_motion_blocked(void)
{
    return (motion_blocked_mask & CHASSIS_MOTION_BLOCK_MASK) != 0U;
}

static uint32_t ticks_from_ms(uint32_t ms)
{
    uint32_t ticks = (ms * osKernelGetTickFreq() + 999U) / 1000U;
    return ticks != 0U ? ticks : 1U;
}

static void motor_bus_x42s_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint8_t rx_ring_pop(uint8_t *value)
{
    uint16_t tail;
    if (value == NULL || rx_tail == rx_head)
        return 0U;
    tail = rx_tail;
    *value = rx_ring[tail];
    rx_tail = (uint16_t)((tail + 1U) % MOTOR_BUS_RX_RING_SIZE);
    return 1U;
}

static uint8_t motor_bus_x42s_start_rx_dma(void)
{
    rx_dma_armed = 0U;
    if (HAL_UART_AbortReceive(&huart3) != HAL_OK) return 0U;
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    rx_head = rx_tail = rx_dma_last = rx_frame_used = 0U;
    rx_restart_req = 0U;
    rx_dma_armed = 1U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_dma_buf, sizeof(rx_dma_buf)) == HAL_OK) return 1U;
    rx_dma_armed = 0U;
    rx_restart_req = 1U;
    return 0U;
}

void motor_bus_x42s_rx_event(void)
{
    if (rx_dma_armed && !rx_restart_req) {
        uint16_t pos = (uint16_t)((sizeof(rx_dma_buf) - __HAL_DMA_GET_COUNTER(huart3.hdmarx)) % sizeof(rx_dma_buf));
        while (rx_dma_last != pos) {
            uint16_t next = (uint16_t)((rx_head + 1U) % MOTOR_BUS_RX_RING_SIZE);
            if (next == rx_tail) {
                rx_restart_req = 1U;
                break;
            }
            rx_ring[rx_head] = rx_dma_buf[rx_dma_last];
            rx_dma_last = (uint16_t)((rx_dma_last + 1U) % sizeof(rx_dma_buf));
            rx_head = next;
        }
    }
    motor_bus_x42s_wake_task();
}

static void cache_store_position(uint8_t addr, int32_t angle_tenths)
{
    axis_cache[addr].position = angle_tenths;
    axis_cache[addr].position_ms = HAL_GetTick();
    axis_cache[addr].position_valid = 1U;
}

static void cache_store_status(uint8_t addr, uint8_t flags)
{
    axis_cache[addr].status_flags = flags;
    axis_cache[addr].status_ms = HAL_GetTick();
    axis_cache[addr].status_valid = 1U;
}

static uint8_t motor_bus_x42s_reply_matches(uint8_t addr, uint8_t func, uint8_t code)
{
    return rx_expect_reply && motor_bus_reply_matches(query_out_addr, query_out_func,
        addr, func, code, expect_reply_ctrl, HAL_GetTick(), reply_deadline_ms);
}

/* 收到回帧：记录匹配事务的延迟、把该地址的失联计数清零 */
static void motor_bus_x42s_note_reply(uint8_t addr, uint8_t matches)
{
    uint32_t cycles;
    uint32_t us;

    if (matches)
    {
        cycles = DWT->CYCCNT - query_sent_cycles;
        us = cycles / (SystemCoreClock / 1000000U);
        if (us > reply_latency_max_us)
            reply_latency_max_us = us;
    }
    if (addr <= MOTOR_BUS_CACHE_ADDR_MAX)
    {
        addr_timeout_count[addr] = 0U;
        addr_offline_until_ms[addr] = 0U;
    }
}

/* 消费 RX 环形缓冲里的完整回复并写缓存。只在总线任务上下文调用。 */
static void motor_bus_x42s_parse_rx(void)
{
    static uint8_t frame_buf[37];
    static uint8_t expect;
    uint8_t byte;

    for (uint16_t budget = MOTOR_BUS_RX_RING_SIZE; budget && !rx_restart_req && rx_ring_pop(&byte); --budget)
    {
        if (rx_frame_used == 0U)
        {
            if (byte != 0U && byte <= MOTOR_BUS_CACHE_ADDR_MAX)
                frame_buf[rx_frame_used++] = byte;
            continue;
        }
        if (rx_frame_used == 1U)
        {
            expect = motor_bus_reply_length(byte);
            if (expect == 0U || expect > (uint8_t)sizeof(frame_buf))
            {
                rx_frame_used = 0U;
                if (byte != 0U && byte <= MOTOR_BUS_CACHE_ADDR_MAX)
                    frame_buf[rx_frame_used++] = byte;
                continue;
            }
            frame_buf[rx_frame_used++] = byte;
            continue;
        }
        frame_buf[rx_frame_used++] = byte;
        if (rx_frame_used < expect)
            continue;

        rx_frame_used = 0U;
        int32_t angle_tenths = 0;
        if (frame_buf[expect - 1U] != X42S_FRAME_END || frame_buf[0] == 0U)
            continue;
        if (frame_buf[1] == X42S_READ_POSITION && !motor_bus_decode_position(frame_buf, &angle_tenths))
            continue;
        if (frame_buf[1] == X42S_READ_RPM && frame_buf[2] > 1U)
            continue;
        uint8_t matches = motor_bus_x42s_reply_matches(frame_buf[0], frame_buf[1], frame_buf[2]);
        motor_bus_x42s_note_reply(frame_buf[0], matches);
        if (matches)
        {
            matched_control_ok = frame_buf[1] == query_out_func && frame_buf[2] == 0x02U;
            rx_expect_reply = 0U;
            expect_reply_ctrl = 0U;
        }

        {
            uint8_t addr = frame_buf[0];
            uint8_t func = frame_buf[1];

            if (func == X42S_READ_POSITION)
            {
                cache_store_position(addr, angle_tenths);
            }
            else if (func == X42S_READ_STATUS)
            {
                cache_store_status(addr, frame_buf[2]);
            }
            else if (func == X42S_READ_RPM)
            {
                uint8_t i;
                uint16_t magnitude = (uint16_t)(((uint16_t)frame_buf[3] << 8) |
                                                frame_buf[4]);
                int16_t rpm = (frame_buf[2] != 0U)
                                  ? (int16_t)-(int32_t)magnitude
                                  : (int16_t)magnitude;
                axis_cache[addr].rpm_x10 = rpm;
                axis_cache[addr].rpm_ms = HAL_GetTick();
                axis_cache[addr].rpm_valid = 1U;
                for (i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
                {
                    if (feedback_addresses[i] == addr)
                    {
                        actual_rpm_x10[i] = rpm;
                        actual_valid_mask |= (uint16_t)(1U << i);
                        break;
                    }
                }
            }
            else if (func == 0x0AU)
            {
                axis_cache[addr].clear_seq++;
                axis_cache[addr].clear_status = frame_buf[2];
            }
        }
    }
}

static HAL_StatusTypeDef send_dma(const uint8_t *frame, uint16_t length,
                                  uint8_t guarded, motor_bus_x42s_start_guard_t guard);

static HAL_StatusTypeDef motor_bus_x42s_send_query(uint8_t address, uint8_t func)
{
    const uint8_t frame[3] = {address, func, X42S_FRAME_END};
    if (transport_fault || rx_restart_req || tx_active) return HAL_ERROR;
    tx_active = 1U;
    HAL_StatusTypeDef status = send_dma(frame, sizeof(frame), 0U, NULL);
    tx_active = 0U;
    if (status == HAL_OK) {
        query_out_addr = address;
        query_out_func = func;
        query_sent_cycles = last_tx_cycles;
    }
    return status;
}

/* 地址是否处于离线退避期 */
static uint8_t addr_is_offline(uint8_t addr, uint32_t now_ms)
{
    return ((int32_t)(addr_offline_until_ms[addr] - now_ms) > 0) ? 1U : 0U;
}

/* Reserve time for observed wheel speeds even during frequent position queries. */
static uint8_t query_wheel_rpm(uint32_t now)
{
    if (!feedback_enabled) return 0U;
    for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i) {
        uint8_t address = feedback_addresses[feedback_index];
        feedback_index = (uint8_t)((feedback_index + 1U) % CHASSIS_MOTOR_COUNT);
        if (addr_is_offline(address, now) || address_motion_blocked(address)) continue;
        if (motor_bus_x42s_send_query(address, X42S_READ_RPM) != HAL_OK) return 0U;
        next_rpm_ms = HAL_GetTick() + MOTOR_BUS_RPM_POLL_MS;
        return 1U;
    }
    return 0U;
}

static uint8_t take_pending_from(uint32_t *mask, uint8_t *rr_next, uint8_t func,
                                 uint8_t *address, uint8_t *func_out, uint32_t now_ms)
{
    const uint8_t count = MOTOR_BUS_CACHE_ADDR_MAX;
    for (uint8_t k = 0U; k < count; ++k) {
        uint8_t addr = (uint8_t)(1U + ((*rr_next - 1U + k) % count));
        if ((*mask & (1UL << addr)) == 0U) continue;
        *mask &= ~(1UL << addr);
        if (addr_is_offline(addr, now_ms)) continue;
        *address = addr;
        *func_out = func;
        *rr_next = (uint8_t)((addr % count) + 1U);
        return 1U;
    }
    return 0U;
}

/* Alternate position and status when both have requests. Continuous odometry
 * reads must leave room for motor protection and enable-state checks. */
static uint8_t take_pending_query(uint8_t *address, uint8_t *func, uint32_t now_ms)
{
    static uint8_t next = 0U;
    static uint8_t rr_next[2] = {1U, 1U};
    static const uint8_t functions[2] = {X42S_READ_POSITION, X42S_READ_STATUS};
    volatile uint32_t *requests[2] = {&pending_position_mask, &pending_status_mask};
    uint32_t primask = __get_PRIMASK();
    uint8_t found = 0U;
    __disable_irq();
    for (unsigned i = 0; i < 2U && !found; ++i) {
        uint8_t index = (uint8_t)((next + i) & 1U);
        uint32_t mask = *requests[index];
        found = take_pending_from(&mask, &rr_next[index], functions[index], address, func, now_ms);
        *requests[index] = mask;
        if (found) next = (uint8_t)(index ^ 1U);
    }
    __set_PRIMASK(primask);
    return found;
}

static HAL_StatusTypeDef send_frame_async(const uint8_t *frame, uint16_t length)
{
    motor_bus_x42s_tx_item_t item;
    if (__get_IPSR() != 0U || osKernelGetState() != osKernelRunning ||
        tx_queue == NULL || tx_task_id == NULL ||
        frame == NULL || length < 3U || length > MOTOR_BUS_MAX_FRAME_SIZE)
        return HAL_ERROR;
    /* 停止帧（0xFE）永远放行：故障/阻塞时也必须能把电机停下来。
     * 运动封锁按地址隔离，机械臂轴故障不能封锁底盘四轮。 */
    if (frame[1] != X42S_STOP && (transport_fault != 0U ||
        (is_motion_command(frame[1]) && address_motion_blocked(frame[0]))))
        return HAL_ERROR;
    memset(&item, 0, sizeof(item));
    memcpy(item.data, frame, length);
    item.length = length;
    item.queued_ms = HAL_GetTick();
    if (osMessageQueuePut(tx_queue, &item, 0U, 0U) == osOK) {
        motor_bus_x42s_wake_task();
        return HAL_OK;
    }
    ++queue_full;
    return HAL_BUSY;
}

static uint8_t finish_reply_window(void)
{
    while (rx_expect_reply) {
        motor_bus_x42s_parse_rx();
        if (!rx_restart_req && !rx_expect_reply) break;
        if (rx_restart_req || (int32_t)(HAL_GetTick() - reply_deadline_ms) >= 0) {
            if (expect_reply_ctrl && query_out_addr <= MOTOR_BUS_CACHE_ADDR_MAX) {
                motor_bus_begin_quiet(&quiet[query_out_addr], HAL_GetTick(), MOTOR_BUS_CONTROL_ACK_MS);
            }
            rx_expect_reply = expect_reply_ctrl = rx_frame_used = 0U;
            return 0U;
        }
        (void)osThreadFlagsWait(MOTOR_BUS_RX_EVENT_FLAG, osFlagsWaitAny, ticks_from_ms(1U));
    }
    return 1U;
}

static HAL_StatusTypeDef send_dma(const uint8_t *frame, uint16_t length,
                                  uint8_t guarded, motor_bus_x42s_start_guard_t guard)
{
    HAL_StatusTypeDef status;
    uint32_t irq;
    /* An RTOS tick can be nearly due. If the minimum gap has not elapsed,
     * delay for two ticks to guarantee at least one full millisecond. */
    if (needs_gap && ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U ||
        DWT->CYCCNT - last_tx_cycles < MOTOR_BUS_FRAME_GAP_US * (SystemCoreClock / 1000000U)))
        (void)osDelay(ticks_from_ms(1U) + 1U);
    memcpy(dma_frame, frame, length);
    tx_error = 0U;
    (void)osThreadFlagsClear(MOTOR_BUS_TX_DONE_FLAG);

    /* Check cancellation and submit UART DMA atomically. */
    irq = __get_PRIMASK();
    __disable_irq();
    if ((frame[1] != X42S_STOP && rx_restart_req) ||
        (guarded && (safety_is_estop() || (guard != NULL && !guard())))) {
        __set_PRIMASK(irq);
        return HAL_BUSY;
    }
    status = HAL_UART_Transmit_DMA(&huart3, dma_frame, length);
    __set_PRIMASK(irq);
    if (status == HAL_OK) {
        uint32_t flags = osThreadFlagsWait(MOTOR_BUS_TX_DONE_FLAG, osFlagsWaitAny,
                                          ticks_from_ms(MOTOR_BUS_TX_TIMEOUT_MS));
        if ((flags & osFlagsError) != 0U)
            status = flags == osFlagsErrorTimeout ? HAL_TIMEOUT : HAL_ERROR;
        else if ((flags & MOTOR_BUS_TX_DONE_FLAG) == 0U || tx_error != 0U)
            status = HAL_ERROR;
    }
    if (status != HAL_OK) {
        /* Retain the DMA buffer if the hardware could not be stopped. */
        if (HAL_UART_AbortTransmit(&huart3) != HAL_OK) transport_fault = 1U;
        (void)osThreadFlagsClear(MOTOR_BUS_TX_DONE_FLAG);
        if (status == HAL_BUSY) status = HAL_ERROR;
    }
    last_tx_cycles = DWT->CYCCNT;
    needs_gap = 1U;
    return status;
}

static uint8_t has_ack(uint8_t command)
{
    return command == X42S_TRAJECTORY_POSITION || command == X42S_VELOCITY ||
           command == X42S_STOP || command == X42S_ENABLE || command == X42S_SET_MODE ||
           command == 0x0AU || command == 0x0EU;
}

static void drain_old_ack(uint8_t address)
{
    if (address > MOTOR_BUS_CACHE_ADDR_MAX || !quiet[address].active) return;
    while (motor_bus_is_quiet(&quiet[address], HAL_GetTick())) {
        motor_bus_x42s_parse_rx();
        (void)osThreadFlagsWait(MOTOR_BUS_RX_EVENT_FLAG, osFlagsWaitAny, ticks_from_ms(1U));
    }
    motor_bus_x42s_parse_rx();
    rx_frame_used = 0U;
    quiet[address].active = 0U;
}

static HAL_StatusTypeDef worker_send(const uint8_t *frame, uint16_t length, uint32_t queued_ms,
                                     motor_bus_send_kind_t kind, motor_bus_x42s_start_guard_t guard)
{
    uint8_t address = frame[0];
    uint8_t command = frame[1];
    uint8_t sync_start = kind == MOTOR_BUS_SEND_SYNC;
    uint8_t optional_motion_ack =
        kind == MOTOR_BUS_SEND_PRELOAD && command == X42S_VELOCITY;
    uint8_t reply_address = kind == MOTOR_BUS_SEND_SYNC ? MOTOR_BUS_X42S_SYNC_ACK_ADDR : address;
    uint8_t checked = kind != MOTOR_BUS_SEND_ASYNC;
    uint8_t motion = kind == MOTOR_BUS_SEND_PRELOAD || kind == MOTOR_BUS_SEND_SYNC ||
                     command == X42S_TRAJECTORY_POSITION || command == X42S_VELOCITY;
    HAL_StatusTypeDef status;

    (void)finish_reply_window();
    drain_old_ack(reply_address);
    motor_bus_x42s_parse_rx();
    if (transport_fault || (command != X42S_STOP && rx_restart_req) ||
        (motion && address_motion_blocked(address))) return HAL_ERROR;
    if (motion && HAL_GetTick() - queued_ms > MOTOR_BUS_MOTION_MAX_AGE_MS) {
        ++stale_motion;
        return HAL_TIMEOUT;
    }

    tx_active = 1U;
    status = send_dma(frame, length, motion || command == X42S_ENABLE || guard != NULL, guard);
    if (status == HAL_OK) {
        if (kind == MOTOR_BUS_SEND_SYNC) {
            /* Allow for the partial first HAL tick after UART transmission completes. */
            uint32_t query_after = HAL_GetTick() + MOTOR_BUS_X42S_SYNC_QUERY_GAP_MS + 1U;
            if (motor_bus_before(next_query_ms, query_after))
                next_query_ms = query_after;
        }
        ++tx_completed;
        if (command == X42S_STOP || is_motion_command(command)) {
            clear_address_motion_blocked(address);
            if (address <= MOTOR_BUS_CACHE_ADDR_MAX)
                motion_fail_count[address] = 0U;
        }
        if (command == X42S_TRAJECTORY_POSITION) ++fd_sent_count;
        if (command == 0x0AU) ++clear_sent_count;
    } else if (status != HAL_BUSY) {
        ++tx_failed;
        if (is_motion_command(command) && address <= MOTOR_BUS_CACHE_ADDR_MAX &&
            ++motion_fail_count[address] >= 3U) {
            motion_fail_count[address] = 0U;
            set_address_motion_blocked(address);
        }
    }

    if (status == HAL_OK && reply_address != 0U && (checked || has_ack(command))) {
        query_out_addr = reply_address;
        query_out_func = command;
        query_sent_cycles = last_tx_cycles;
        reply_deadline_ms = HAL_GetTick() + (checked ? MOTOR_BUS_CONTROL_ACK_MS : MOTOR_BUS_REPLY_TIMEOUT_MS);
        expect_reply_ctrl = 1U;
        matched_control_ok = 0U;
        rx_expect_reply = 1U;
        if (sync_start || optional_motion_ack) {
            /* Motion frames already left the UART. A lost or error ACK must
             * not turn the whole chassis into a fault; wheel-speed supervision
             * resends the same command if a wheel did not actually run. STOP,
             * ENABLE and SET_MODE remain ACK-checked. */
            uint8_t replied = finish_reply_window();
            if (!replied || !matched_control_ok)
                ++optional_ack_misses;
        } else if (checked) {
            if (!finish_reply_window()) status = HAL_TIMEOUT;
            else if (!matched_control_ok) status = HAL_ERROR;
            if (status != HAL_OK) ++tx_failed;
        }
    } else if (checked && status == HAL_TIMEOUT) {
        motor_bus_begin_quiet(&quiet[reply_address], HAL_GetTick(), MOTOR_BUS_CONTROL_ACK_MS);
    }
    tx_active = 0U;
    return status;
}

void motor_bus_x42s_wake_task(void)
{
    if (tx_task_id != NULL) (void)osThreadFlagsSet(tx_task_id, MOTOR_BUS_RX_EVENT_FLAG);
}

HAL_StatusTypeDef motor_bus_x42s_send_control(const uint8_t *frame, uint16_t length,
                                            motor_bus_send_kind_t kind, motor_bus_x42s_start_guard_t guard)
{
    if (osKernelGetState() != osKernelRunning || tx_task_id == NULL || osThreadGetId() != tx_task_id ||
        frame == NULL || length < 3U || length > MOTOR_BUS_MAX_FRAME_SIZE ||
        kind == MOTOR_BUS_SEND_ASYNC || frame[0] > MOTOR_BUS_CACHE_ADDR_MAX ||
        (frame[0] == 0U) != (kind == MOTOR_BUS_SEND_SYNC)) return HAL_ERROR;
    return worker_send(frame, length, HAL_GetTick(), kind, guard);
}

HAL_StatusTypeDef motor_bus_x42s_transport_init(void)
{
    motor_bus_x42s_dwt_init();
    feedback_enabled = MOTOR_BUS_FEEDBACK_ENABLE != 0U ? 1U : 0U;
    feedback_index = 0U;
    actual_valid_mask = 0U;
    memset((void *)actual_rpm_x10, 0, sizeof(actual_rpm_x10));
    if (tx_queue == NULL)
        tx_queue = osMessageQueueNew(MOTOR_BUS_TX_QUEUE_LENGTH, sizeof(motor_bus_x42s_tx_item_t), NULL);
    if (tx_queue == NULL)
        return HAL_ERROR;
    return motor_bus_x42s_start_rx_dma() ? HAL_OK : HAL_ERROR;
}

void motor_bus_x42s_task(void *argument)
{
    (void)argument;
    motor_bus_x42s_tx_item_t item;
    tx_task_id = osThreadGetId();
    for (;;) {
        uint32_t now;

        safety_beat(SAFETY_BEAT_MOTOR_BUS);
        now = HAL_GetTick();
        if (rx_restart_req && (int32_t)(now - rx_retry_ms) >= 0) {
            if (rx_expect_reply && query_out_addr <= MOTOR_BUS_CACHE_ADDR_MAX)
                motor_bus_begin_quiet(&quiet[query_out_addr], now, MOTOR_BUS_CONTROL_ACK_MS);
            rx_expect_reply = expect_reply_ctrl = 0U;
            rx_retry_ms = now + MOTOR_BUS_RX_RETRY_MS;
            (void)motor_bus_x42s_start_rx_dma();
        }
        motor_bus_x42s_parse_rx();

        /* Finish the outstanding transaction before considering another query. */
        if (rx_expect_reply != 0U)
        {
            if ((int32_t)(HAL_GetTick() - reply_deadline_ms) < 0)
            {
                (void)osThreadFlagsWait(MOTOR_BUS_RX_EVENT_FLAG, osFlagsWaitAny,
                                        ticks_from_ms(1U));
                continue;
            }
            rx_expect_reply = rx_frame_used = 0U;
            if (expect_reply_ctrl != 0U)
            {
                if (query_out_addr <= MOTOR_BUS_CACHE_ADDR_MAX) {
                    motor_bus_begin_quiet(&quiet[query_out_addr], HAL_GetTick(), MOTOR_BUS_CONTROL_ACK_MS);
                }
                expect_reply_ctrl = 0U;
            }
            else if (query_out_addr <= MOTOR_BUS_CACHE_ADDR_MAX)
            {
                ++query_timeout_count;
                if (addr_timeout_count[query_out_addr] < 255U)
                    addr_timeout_count[query_out_addr]++;
                if (addr_timeout_count[query_out_addr] >= MOTOR_BUS_OFFLINE_MISS_LIMIT)
                {
                    addr_timeout_count[query_out_addr] = 0U;
                    addr_offline_until_ms[query_out_addr] =
                        HAL_GetTick() + MOTOR_BUS_OFFLINE_BACKOFF_MS;
                }
            }
        }

        if (motor_bus_chassis_service(HAL_GetTick())) continue;

        /* 2) 查询节拍到了：待发读请求优先，其次底盘反馈轮询（离线地址跳过） */
        now = HAL_GetTick();
        if (rx_expect_reply == 0U && osMessageQueueGetCount(tx_queue)==0U &&
            (int32_t)(now - next_query_ms) >= 0 && transport_fault == 0U &&
            rx_restart_req == 0U && tx_active == 0U) {
            uint8_t q_addr = 0U;
            uint8_t q_func = 0U;
            uint8_t sent = 0U;
            if ((int32_t)(now - next_rpm_ms) >= 0) sent = query_wheel_rpm(now);
            if (!sent) {
                if (take_pending_query(&q_addr, &q_func, now))
                    sent = motor_bus_x42s_send_query(q_addr, q_func) == HAL_OK;
                else
                    sent = query_wheel_rpm(now);
            }
            if (sent != 0U) {
                ++query_sent_count;
                next_query_ms = HAL_GetTick() + MOTOR_BUS_QUERY_PERIOD_MS;
                expect_reply_ctrl = 0U;
                rx_expect_reply = 1U;
                reply_deadline_ms = HAL_GetTick() + MOTOR_BUS_REPLY_TIMEOUT_MS;
                continue;
            }
            /* 当前没有可发的查询（地址都在退避期）：等下一拍 */
            next_query_ms = now + MOTOR_BUS_QUERY_PERIOD_MS;
        }

        /* 4) 发送控制帧；没有帧时等 IDLE 事件（DMA 收到数据）或 1ms 超时 */
        if (osMessageQueueGet(tx_queue, &item, NULL, 0U) != osOK)
        {
            (void)osThreadFlagsWait(MOTOR_BUS_RX_EVENT_FLAG, osFlagsWaitAny,
                                    ticks_from_ms(1U));
            continue;
        }
        (void)worker_send(item.data, item.length, item.queued_ms, MOTOR_BUS_SEND_ASYNC, NULL);
    }
}

void motor_bus_x42s_uart_tx_complete(void)
{
    if (tx_task_id != NULL)
        (void)osThreadFlagsSet(tx_task_id, MOTOR_BUS_TX_DONE_FLAG);
}

void motor_bus_x42s_uart_error(void)
{
    if (tx_active != 0U) {
        tx_error = 1U;
        if (tx_task_id != NULL)
            (void)osThreadFlagsSet(tx_task_id, MOTOR_BUS_TX_DONE_FLAG);
    }
}

void motor_bus_x42s_uart_rx_error(void)
{
    /* 只置标志：HAL/DMA 重启放在总线任务上下文，避免在 ISR 里调用非 ISR 安全 API */
    rx_restart_req = 1U;
    if (tx_task_id != NULL)
        (void)osThreadFlagsSet(tx_task_id, MOTOR_BUS_RX_EVENT_FLAG);
}

void motor_bus_x42s_get_query_debug(uint16_t *sent, uint16_t *timeouts,
                            uint16_t *pending_pos, uint8_t *pos_valid_mask,
                            uint8_t *offline_mask)
{
    uint8_t addr;
    uint16_t pending;
    uint8_t valid_mask = 0U;
    uint8_t offline = 0U;
    uint32_t now = HAL_GetTick();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pending = (uint16_t)pending_position_mask;
    __set_PRIMASK(primask);
    for (addr = 1U; addr <= MOTOR_BUS_CACHE_ADDR_MAX; ++addr)
    {
        if (addr > 8U) break;
        if (axis_cache[addr].position_valid != 0U) valid_mask |= (uint8_t)(1U << (addr - 1U));
        if (addr_is_offline(addr, now) != 0U) offline |= (uint8_t)(1U << (addr - 1U));
    }
    if (sent != NULL) *sent = query_sent_count;
    if (timeouts != NULL) *timeouts = query_timeout_count;
    if (pending_pos != NULL) *pending_pos = pending;
    if (pos_valid_mask != NULL) *pos_valid_mask = valid_mask;
    if (offline_mask != NULL) *offline_mask = offline;
}

uint8_t motor_bus_x42s_get_rpm(uint8_t address, int16_t *rpm_x10, uint32_t *stamp_ms)
{
    uint32_t primask;
    int16_t rpm;
    uint32_t ts;
    uint8_t valid;
    if (rpm_x10 == NULL || address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    rpm = axis_cache[address].rpm_x10;
    ts = axis_cache[address].rpm_ms;
    valid = axis_cache[address].rpm_valid;
    __set_PRIMASK(primask);
    if (valid == 0U) return 0U;
    *rpm_x10 = rpm;
    if (stamp_ms != NULL) *stamp_ms = ts;
    return 1U;
}

void motor_bus_x42s_get_actual_rpm_x10(int16_t rpm_x10[4], uint16_t *valid_mask)
{
    uint32_t i;
    uint32_t primask;
    if (rpm_x10 == NULL || valid_mask == NULL)
        return;
    primask = __get_PRIMASK();
    __disable_irq();
    for (i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        rpm_x10[i] = actual_rpm_x10[i];
    *valid_mask = actual_valid_mask;
    if (primask == 0U)
        __enable_irq();
}

/* ---------------- 异步读取接口（非阻塞） ---------------- */

HAL_StatusTypeDef motor_bus_x42s_request_position(uint8_t address)
{
    uint32_t primask;
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    primask = __get_PRIMASK();
    __disable_irq();
    pending_position_mask |= (1UL << address);
    if (primask == 0U)
        __enable_irq();
    return HAL_OK;
}

HAL_StatusTypeDef motor_bus_x42s_request_status(uint8_t address)
{
    uint32_t primask;
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    primask = __get_PRIMASK();
    __disable_irq();
    pending_status_mask |= (1UL << address);
    if (primask == 0U)
        __enable_irq();
    return HAL_OK;
}

uint8_t motor_bus_x42s_get_position(uint8_t address, int32_t *tenths, uint32_t *age_ms)
{
    uint32_t primask;
    int32_t pos;
    uint32_t ts;
    uint8_t valid;

    if (tenths == NULL || address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    pos = axis_cache[address].position;
    ts = axis_cache[address].position_ms;
    valid = axis_cache[address].position_valid;
    if (primask == 0U)
        __enable_irq();
    if (valid == 0U)
        return 0U;
    *tenths = pos;
    if (age_ms != NULL)
        *age_ms = HAL_GetTick() - ts;
    return 1U;
}

uint8_t motor_bus_x42s_get_status_flags(uint8_t address, uint8_t *flags, uint32_t *age_ms)
{
    uint32_t primask;
    uint8_t value;
    uint32_t ts;
    uint8_t valid;

    if (flags == NULL || address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    value = axis_cache[address].status_flags;
    ts = axis_cache[address].status_ms;
    valid = axis_cache[address].status_valid;
    if (primask == 0U)
        __enable_irq();
    if (valid == 0U)
        return 0U;
    *flags = value;
    if (age_ms != NULL)
        *age_ms = HAL_GetTick() - ts;
    return 1U;
}

/* 位置清零（0x0A 0x6D）：排队发送，不阻塞；应答由解析器累计到 clear_seq。 */
HAL_StatusTypeDef motor_bus_x42s_clear_position(uint8_t address)
{
    const uint8_t frame[] = {address, 0x0AU, 0x6DU, 0x6BU};
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    return send_frame_async(frame, (uint16_t)sizeof(frame));
}

uint8_t motor_bus_x42s_get_clear_seq(uint8_t address, uint8_t *seq)
{
    uint32_t primask;
    if (seq == NULL || address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    *seq = axis_cache[address].clear_seq;
    if (primask == 0U)
        __enable_irq();
    return 1U;
}

HAL_StatusTypeDef motor_bus_x42s_clear_protection(uint8_t address)
{
    const uint8_t frame[] = {address, 0x0EU, 0x52U, 0x6BU};
    if (address == 0U)
        return HAL_ERROR;
    return send_frame_async(frame, (uint16_t)sizeof(frame));
}

uint8_t motor_bus_x42s_get_clear_status(uint8_t address, uint8_t *status)
{
    uint32_t primask;
    if (status == NULL || address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    *status = axis_cache[address].clear_status;
    if (primask == 0U)
        __enable_irq();
    return 1U;
}

void motor_bus_x42s_invalidate_position(uint8_t address)
{
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return;
    axis_cache[address].position_valid = 0U;
    (void)motor_bus_x42s_request_position(address);
}

void motor_bus_x42s_invalidate_status(uint8_t address)
{
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return;
    axis_cache[address].status_valid = 0U;
    (void)motor_bus_x42s_request_status(address);
}

HAL_StatusTypeDef motor_bus_x42s_set_ctrl_mode(uint8_t address, uint8_t mode, uint8_t save_to_flash)
{
    const uint8_t frame[] = {address, X42S_SET_MODE, 0x69U, save_to_flash, mode, X42S_FRAME_END};
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_enable(uint8_t address, uint8_t enable, uint8_t synchronized)
{
    const uint8_t frame[] = {address, X42S_ENABLE, 0xABU, enable, synchronized, X42S_FRAME_END};
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_set_velocity(uint8_t address, int16_t rpm, uint16_t acceleration,
                                            uint8_t synchronized)
{
    uint8_t frame[X42S_VELOCITY_SIZE];
    uint32_t rpm_x10 = (uint32_t)(rpm < 0 ? -(int32_t)rpm : rpm) * 10U;
    if (rpm == 0) return motor_bus_x42s_stop(address, synchronized);
    if (rpm_x10 > MOTOR_BUS_X42S_MAX_RPM * 10U) rpm_x10 = MOTOR_BUS_X42S_MAX_RPM * 10U;
    motor_bus_velocity_frame(frame, address, rpm < 0, (uint16_t)rpm_x10, acceleration, synchronized);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_set_position(uint8_t address, int32_t angle_tenths, uint16_t rpm,
                                             uint16_t acceleration, uint16_t deceleration,
                                             uint8_t reference, uint8_t synchronized)
{
    uint8_t frame[X42S_POSITION_SIZE];
    if (address == 0U || reference > X42S_FROM_ACTUAL_POSITION || synchronized > X42S_PRELOAD ||
        rpm == 0U || rpm > MOTOR_BUS_X42S_MAX_RPM) return HAL_ERROR;
    motor_bus_position_frame(frame, address, angle_tenths, (uint16_t)(rpm * 10U),
                             acceleration, deceleration, reference, synchronized);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_send_control_retry(const uint8_t *frame, uint16_t length)
{
    HAL_StatusTypeDef status = HAL_ERROR;
    const uint32_t gap = ticks_from_ms(MOTOR_BUS_X42S_SYNC_GAP_MS) + 1U;
    if (frame == NULL) return HAL_ERROR;
    for (unsigned attempt = 0U; attempt < 3U; ++attempt) {
        if (safety_is_estop()) return HAL_BUSY;
        (void)osDelay(gap);
        status = motor_bus_x42s_send_control(frame, length, MOTOR_BUS_SEND_ACK, NULL);
        safety_beat(SAFETY_BEAT_MOTOR_BUS);
        if (status == HAL_OK || status == HAL_BUSY) break;
    }
    return status;
}

HAL_StatusTypeDef motor_bus_x42s_stop(uint8_t address, uint8_t synchronized)
{
    uint8_t frame[X42S_STOP_SIZE];
    motor_bus_stop_frame(frame, address, synchronized);
    return send_frame_async(frame, sizeof(frame));
}

static HAL_StatusTypeDef initialize_drive(uint8_t address)
{
    const uint8_t mode[] = {address, X42S_SET_MODE, 0x69U, 0U, MOTOR_BUS_X42S_CTRL_MODE, X42S_FRAME_END};
    const uint8_t enable[] = {address, X42S_ENABLE, 0xABU, 1U, X42S_EXECUTE_NOW, X42S_FRAME_END};
    HAL_StatusTypeDef status = motor_bus_x42s_chassis_stop(address);
    if (status != HAL_OK) return status;
    status = motor_bus_x42s_send_control_retry(mode, sizeof(mode));
    if (status != HAL_OK) return status;
    return motor_bus_x42s_send_control_retry(enable, sizeof(enable));
}

HAL_StatusTypeDef motor_bus_x42s_init(void)
{
    uint8_t failed = 0U;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        if (safety_is_estop() || initialize_drive(feedback_addresses[i]) != HAL_OK)
            failed = 1U;
        safety_beat(SAFETY_BEAT_MOTOR_BUS);
    }
    return failed == 0U ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef motor_bus_x42s_reinit_motors(void)
{
    if (transport_fault) return HAL_ERROR;
    /* A driver left in Clogging Protect rejects STOP/MODE/ENABLE. Send the
     * clear-protection command synchronously for every chassis address. */
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        const uint8_t clear[] = {feedback_addresses[i], 0x0EU, 0x52U, 0x6BU};
        (void)motor_bus_x42s_send_control_retry(clear, (uint16_t)sizeof(clear));
    }
    motion_blocked_mask &= ~CHASSIS_MOTION_BLOCK_MASK;
    return motor_bus_x42s_init();
}

uint16_t motor_bus_x42s_get_tx_queue_space(void)
{
    if (tx_queue == NULL)
        return 0U;
    return (uint16_t)osMessageQueueGetSpace(tx_queue);
}

uint32_t motor_bus_x42s_get_reply_latency_max_us(void)
{
    return reply_latency_max_us;
}

void motor_bus_x42s_get_tx_counters(uint16_t *fd_sent, uint16_t *clear_sent)
{
    if (fd_sent != NULL)
        *fd_sent = fd_sent_count;
    if (clear_sent != NULL)
        *clear_sent = clear_sent_count;
}

void motor_bus_x42s_get_stats(motor_bus_x42s_stats_t *stats)
{
    if (stats == NULL)
        return;
    stats->tx_completed = tx_completed;
    stats->tx_failed = tx_failed;
    stats->queue_full = queue_full;
    stats->stale_motion = stale_motion;
    stats->optional_ack_misses = optional_ack_misses;
    stats->faulted = transport_fault;
    stats->motion_blocked = motion_blocked_mask != 0U ? 1U : 0U;
    stats->pending = tx_queue != NULL ? osMessageQueueGetCount(tx_queue) + tx_active : 0U;
}
