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
#define MOTOR_BUS_WAKE_FLAG (1U << 0)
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
    volatile uint8_t homing_flags;  /* 0x3B：bit2 回零中 / bit3 回零失败 */
    volatile uint32_t homing_ms;
    volatile uint8_t homing_valid;
    volatile uint8_t clear_seq;     /* 0x0A 清零命令应答计数 */
    volatile uint8_t clear_status;  /* 0x0A 应答里的状态字节（02 成功） */
    volatile int16_t rpm_x10;       /* 0x35 实测转速（0.1RPM） */
    volatile uint32_t rpm_ms;       /* 0x35 应答时刻 */
    volatile uint8_t rpm_valid;
} motor_bus_x42s_axis_cache_t;

static motor_bus_x42s_axis_cache_t axis_cache[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static volatile uint32_t pending_position_mask;
static volatile uint32_t pending_status_mask;
static volatile uint32_t pending_homing_mask;

typedef struct {
    uint8_t data[MOTOR_BUS_MAX_FRAME_SIZE];
    uint16_t length, z_generation;
    uint32_t queued_ms;
} motor_bus_x42s_tx_item_t;

static osMessageQueueId_t tx_queue;
static osThreadId_t tx_task_id;
typedef enum { BUS_IDLE, BUS_TX, BUS_REPLY, BUS_TX_ABORT } bus_phase_t;
typedef enum { REPLY_QUERY, REPLY_OPTIONAL, REPLY_REQUIRED } reply_kind_t;
static bus_phase_t phase;
static struct {
    uint8_t chassis;
    uint8_t address, function;
    uint8_t active_query;
    reply_kind_t reply;
    uint32_t deadline;
} transfer;
static volatile uint8_t tx_error, tx_done, tx_abort_done;
static volatile uint32_t tx_done_ms, tx_done_cycles;
static uint8_t tx_quarantined;
static uint8_t transport_fault_reported;
static volatile uint8_t rx_abort_done;
static uint8_t rx_aborting;
static uint32_t rx_abort_deadline;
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
static uint8_t rx_frame_used;
static HAL_StatusTypeDef reply_result;
static uint8_t reply_matched;
static motor_bus_x42s_tx_item_t queued;
static uint8_t have_queued;

/* Absolute arm profiles. Never replay a backlog of velocity setpoints or
 * queue its emergency FE behind user traffic. BusTask remains the DMA owner. */
#define R_FEED_TIMEOUT_MS 200U
#define ARM_ACK_FAIL_LIMIT 3U
#define ARM_BUS_TURNAROUND_US 2000U
#define ARM_QUERY_TIMEOUT_MS 8U
static uint8_t arm_prefer_status[3];
static struct {
    uint8_t frame[X42S_POSITION_SIZE];
    volatile uint8_t active, pending, failed, stops;
    uint8_t len, flight, streaming;
    uint8_t consec_fail, lock_retries;
    uint32_t feed_ms;
    uint32_t poll_at;
    uint8_t poll_ms, poll_status, retried, wait_ack;
} arm_box[ARM_R_MOTOR_ADDR + 1U];

static uint8_t arm_addr(uint8_t addr)
{
    return addr == ARM_Z_MOTOR_ADDR || addr == ARM_X_MOTOR_ADDR || addr == ARM_R_MOTOR_ADDR;
}

/* All writers hold PRIMASK. A cancelled in-flight reply cannot re-arm R. */
/* 离线退避：连续多次无响应的地址降频探测，避免空地址把总线任务时间耗在超时上 */
static uint8_t addr_timeout_count[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static uint8_t motion_fail_count[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static uint32_t addr_offline_until_ms[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
/* Z-only mailbox. Never put a seek/retreat into the generic FIFO: STOP
 * must be able to revoke an unsent F6/FD, even when that FIFO is full.
 * The bus task is still the sole DMA owner. Epoch separates in-flight
 * replies from a new stage (e.g. the last pre-0A position). */
static struct {
    volatile uint8_t active;
    uint8_t step, length, no_current, inhibited;
    uint8_t frame[MOTOR_BUS_MAX_FRAME_SIZE];
    uint32_t next_ms, start_ms, position_ms, group_seq, feed_ms;
    int32_t position;
    uint8_t flags;
    motor_bus_z_feedback_t fb;
} zb;
static volatile uint16_t z_generation;
static volatile uint8_t z_stop_tries;
static uint8_t z_flight;
static uint32_t z_epoch, z_flight_epoch;

static void r_inhibit(uint8_t addr)
{
    if (!arm_box[addr].failed) arm_box[addr].stops = 3U;
    arm_box[addr].failed = 1U;
    arm_box[addr].streaming = arm_box[addr].pending = 0U;
}

HAL_StatusTypeDef motor_bus_arm_begin(uint8_t addr)
{
    if (!arm_addr(addr)) return HAL_ERROR;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef status = HAL_BUSY;
    if (transport_fault || tx_quarantined || safety_is_estop() || !tx_task_id)
        status = HAL_ERROR;
    else if (!(addr == ARM_Z_MOTOR_ADDR && (zb.active || z_stop_tries)) && !arm_box[addr].active && !arm_box[addr].stops && !arm_box[addr].flight) {
        arm_box[addr].consec_fail = arm_box[addr].lock_retries = 0U;
        arm_box[addr].poll_ms = 0U;
        arm_box[addr].failed = 0U;
        /* Do not inherit a previous idle probe's backoff on MOVE_ABS. */
        addr_timeout_count[addr] = 0U;
        addr_offline_until_ms[addr] = 0U;
        arm_box[addr].active = 1U;
        status = HAL_OK;
    }
    __set_PRIMASK(key);
    return status;
}

HAL_StatusTypeDef motor_bus_arm_ready(uint8_t addr)
{
    if (!arm_addr(addr)) return HAL_ERROR;
    if (!arm_box[addr].active || arm_box[addr].failed || safety_is_estop() || transport_fault || tx_quarantined)
        return HAL_ERROR;
    return arm_box[addr].pending ? HAL_BUSY : HAL_OK;
}

uint8_t motor_bus_arm_cancel(uint8_t addr)
{
    if (!arm_addr(addr)) return 0U;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint8_t active = arm_box[addr].active;
    if (active) r_inhibit(addr);
    __set_PRIMASK(key);
    if (active) motor_bus_x42s_wake_task();
    return active;
}

HAL_StatusTypeDef motor_bus_arm_end(uint8_t addr, uint8_t abort_motion)
{
    if (!arm_addr(addr)) return HAL_ERROR;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (abort_motion && arm_box[addr].active) r_inhibit(addr);
    else if (motor_bus_arm_ready(addr) != HAL_OK || arm_box[addr].streaming) {
        __set_PRIMASK(key);
        return HAL_ERROR;
    }
    if (arm_box[addr].poll_ms) {
        pending_position_mask &= ~(1UL << addr);
        pending_status_mask &= ~(1UL << addr);
        arm_box[addr].poll_ms = 0U;
    }
    arm_box[addr].active = 0U;
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
    return HAL_OK;
}

/* ArmTask runs every 10 ms. Use the 1 ms bus clock for the intermediate
 * 15 ms slot rather than round it to two ArmTask periods. One pending
 * request per profiled axis. A missed deadline never produces a burst. */
static void arm_poll_slot(uint8_t addr, uint8_t status, uint32_t now)
{
    uint32_t bit = 1UL << addr;
    pending_position_mask &= ~bit;
    pending_status_mask &= ~bit;
    if (status) pending_status_mask |= bit;
    else pending_position_mask |= bit;
    arm_box[addr].poll_status = !status;
    arm_box[addr].poll_at = now + arm_box[addr].poll_ms;
    arm_box[addr].retried = 0U;
}

void motor_bus_arm_poll_start(uint8_t addr, uint8_t period_ms, uint8_t invalidate)
{
    if (!arm_addr(addr) || !period_ms) return;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (arm_box[addr].active && !arm_box[addr].failed) {
        if (invalidate) {
            axis_cache[addr].position_valid = 0U;
            axis_cache[addr].status_valid = 0U;
        }
        arm_box[addr].wait_ack = 0U;
        arm_box[addr].poll_ms = period_ms;
        arm_poll_slot(addr, 0U, HAL_GetTick());
    }
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
}

void motor_bus_arm_recheck_status(uint8_t addr)
{
    if (!arm_addr(addr)) return;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (arm_box[addr].active && !arm_box[addr].failed)
        arm_poll_slot(addr, 1U, HAL_GetTick());
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
}

static void schedule_arm_feedback(uint32_t now)
{
    for (uint8_t addr=ARM_Z_MOTOR_ADDR; addr<=ARM_R_MOTOR_ADDR; ++addr) {
        uint32_t key = __get_PRIMASK();
        __disable_irq();
        if (arm_box[addr].active && !arm_box[addr].failed && arm_box[addr].poll_ms &&
            (int32_t)(now-arm_box[addr].poll_at) >= 0 &&
            !((pending_position_mask | pending_status_mask) & (1UL << addr)))
            arm_poll_slot(addr, arm_box[addr].poll_status, now);
        __set_PRIMASK(key);
    }
}

static HAL_StatusTypeDef r_submit(const uint8_t *frame, uint16_t len)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    const uint8_t addr = frame[0];
    HAL_StatusTypeDef status = motor_bus_arm_ready(addr);
    if (status == HAL_OK && len <= sizeof(arm_box[addr].frame)) {
        memcpy(arm_box[addr].frame, frame, len);
        arm_box[addr].len = (uint8_t)len;
        arm_box[addr].wait_ack = frame[1] == X42S_TRAJECTORY_POSITION;
        arm_box[addr].feed_ms = HAL_GetTick();
        arm_box[addr].pending = 1U;
    } else if (status == HAL_OK) status = HAL_ERROR;
    __set_PRIMASK(key);
    if (status == HAL_OK) motor_bus_x42s_wake_task();
    return status;
}


HAL_StatusTypeDef motor_bus_z_begin(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (arm_box[ARM_Z_MOTOR_ADDR].active || arm_box[ARM_Z_MOTOR_ADDR].stops || zb.active || z_stop_tries || tx_queue == NULL || tx_task_id == NULL ||
        transport_fault || tx_quarantined || safety_is_estop()) {
        __set_PRIMASK(key);
        return HAL_ERROR;
    }
    ++z_generation;
    ++z_epoch;
    memset(&zb, 0, sizeof(zb));
    zb.next_ms = zb.feed_ms = HAL_GetTick();
    zb.active = 1U;
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
    return HAL_OK;
}

void motor_bus_z_feedback(motor_bus_z_feedback_t *out)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    *out = zb.fb;
    if (!zb.active || transport_fault || tx_quarantined) out->failed = 1U;
    zb.feed_ms = HAL_GetTick();
    __set_PRIMASK(key);
}

/* Keep the mailbox reserved until the arm task consumes the fault. This
 * also prevents a preempted F6/FD submit falling back to the generic FIFO.
 * Caller holds PRIMASK. */
static void z_inhibit(void)
{
    if (!zb.inhibited) {
        ++z_epoch;
        ++z_generation;
        zb.inhibited = 1U;
        zb.fb.failed = 1U;
        z_stop_tries = 3U;
    }
}

uint8_t motor_bus_z_cancel(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint8_t active = zb.active;
    if (active) {
        zb.fb.cancelled = 1U;
        z_inhibit();
    }
    __set_PRIMASK(key);
    if (active) motor_bus_x42s_wake_task();
    return active;
}

HAL_StatusTypeDef motor_bus_z_end(uint8_t abort_motion)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (abort_motion) {
        z_inhibit();
    } else {
        if (!zb.active || zb.fb.failed || zb.fb.bad_flags || safety_is_estop() ||
            transport_fault || tx_quarantined) {
            __set_PRIMASK(key);
            return HAL_ERROR;
        }
        ++z_epoch;
    }
    zb.active = 0U;
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
    return HAL_OK;
}

static HAL_StatusTypeDef z_submit(const uint8_t *frame, uint16_t len)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (!zb.active || zb.fb.command_pending || zb.fb.failed || zb.fb.bad_flags ||
        (frame[1] != X42S_STOP && frame[1] != X42S_VELOCITY &&
         frame[1] != X42S_TRAJECTORY_POSITION && frame[1] != 0x0EU && frame[1] != 0x0AU)) {
        __set_PRIMASK(key);
        return HAL_ERROR;
    }
    ++z_epoch;
    memcpy(zb.frame, frame, len);
    zb.length = (uint8_t)len;
    zb.fb.command_pending = 1U;
    zb.group_seq = zb.fb.sample = zb.fb.pos_seq = 0U;
    zb.step = 0U;
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
    return HAL_OK;
}

/* Only called for a matched, correctly framed reply. No cache polling,
 * unsolicited traffic or repeated task ticks can advance contact time. */
static void z_capture(const uint8_t *frame, int32_t pos)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (z_flight_epoch == z_epoch && zb.active) {
        switch (frame[1]) {
        case X42S_READ_STATUS:
            zb.flags = frame[2];
            if (!(zb.flags & 1U) || (zb.flags & 8U))
                zb.fb.bad_flags = (uint8_t)((zb.flags & 8U) | ((zb.flags & 1U) ^ 1U));
            break;
        case X42S_READ_POSITION:
            zb.position_ms = HAL_GetTick();
            zb.position = zb.fb.latest_pos = pos;
            ++zb.fb.pos_seq;
            break;
        case X42S_READ_RPM:
            if ((uint32_t)(HAL_GetTick() - zb.start_ms) < ARM_Z_SEEK_SAMPLE_MS) {
                zb.fb.flags = zb.flags;
                zb.fb.position = zb.position;
                zb.fb.sample_pos_seq = zb.fb.pos_seq;
                zb.fb.rpm_abs_x10 = (uint16_t)(((uint16_t)frame[3] << 8) | frame[4]);
                zb.fb.sampled_ms = zb.position_ms;
                zb.fb.sample = zb.group_seq; /* a failed group leaves a gap */
            }
            break;
        case X42S_READ_PHASE_CURRENT:
            zb.fb.phase_ma = (uint16_t)(((uint16_t)frame[2] << 8) | frame[3]);
            break;
        default: break;
        }
    }
    __set_PRIMASK(key);
}

static void z_finish(HAL_StatusTypeDef result, uint32_t now)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    z_flight = 0U;
    if (z_flight_epoch == z_epoch) {
        if (z_stop_tries) {
            z_stop_tries = (result == HAL_OK) ? 0U : (uint8_t)(z_stop_tries - 1U);
        } else if (transfer.reply != REPLY_QUERY) {
            zb.fb.command_pending = 0U;
            zb.fb.command_ms = now;
            zb.fb.failed = (result != HAL_OK);
            zb.next_ms = now;
        } else if (transfer.function == X42S_READ_PHASE_CURRENT) {
            if (result != HAL_OK) zb.no_current = 1U; /* diagnostic only */
            zb.step = 0U;
        } else if (result != HAL_OK) {
            zb.step = 0U; /* discard the incomplete group */
        } else if (++zb.step == 3U && zb.no_current) {
            zb.step = 0U;
        }
    }
    __set_PRIMASK(key);
}

static volatile uint16_t query_sent_count;
static volatile uint16_t query_timeout_count;
/* 回帧延迟统计（DWT 周期计数，用于设定 MOTOR_BUS_REPLY_TIMEOUT_MS） */
static uint32_t query_sent_cycles;
static volatile uint32_t reply_latency_max_us;
/* Dedicated storage remains valid even if a DMA abort itself fails. */
static uint8_t dma_frame[MOTOR_BUS_MAX_FRAME_SIZE];
static uint32_t last_tx_cycles, next_control_ms;
static uint8_t have_tx_end;
static volatile uint32_t last_bus_end_cycles, last_bus_end_ms;
static volatile uint8_t have_bus_end;
static uint8_t last_arm_transfer;

/* Called from RX IRQ and BusTask. Snapshot at the event, not the earlier
 * TX-complete time or the tick sampled before parsing the reply. */
static void mark_bus_end(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    last_bus_end_cycles = DWT->CYCCNT;
    last_bus_end_ms = HAL_GetTick();
    have_bus_end = 1U;
    __set_PRIMASK(key);
}

static uint8_t arm_gap_elapsed(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint32_t age = HAL_GetTick()-last_bus_end_ms;
    uint32_t ticks = DWT->CYCCNT-last_bus_end_cycles;
    uint8_t ok = !have_bus_end || age > ARM_BUS_TURNAROUND_US/1000U ||
                 ticks >= ARM_BUS_TURNAROUND_US * (SystemCoreClock/1000000U);
    __set_PRIMASK(key);
    return ok;
}

static uint8_t arm_traffic(void)
{
    return arm_box[ARM_R_MOTOR_ADDR].active || arm_box[ARM_X_MOTOR_ADDR].active ||
           arm_box[ARM_Z_MOTOR_ADDR].active || last_arm_transfer;
}

static const uint8_t feedback_addresses[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
};

#define CHASSIS_MOTION_BLOCK_MASK \
    ((1UL << CHASSIS_MOTOR_ADDR_0) | (1UL << CHASSIS_MOTOR_ADDR_1) | \
     (1UL << CHASSIS_MOTOR_ADDR_2) | (1UL << CHASSIS_MOTOR_ADDR_3))

static uint8_t is_motion_command(uint8_t command)
{
    return command == X42S_VELOCITY || command == X42S_TRAJECTORY_POSITION ||
           command == X42S_START_HOMING;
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
        if (rx_dma_last != pos) mark_bus_end();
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

static void cache_store_homing_status(uint8_t addr, uint8_t flags)
{
    axis_cache[addr].homing_flags = flags;
    axis_cache[addr].homing_ms = HAL_GetTick();
    axis_cache[addr].homing_valid = 1U;
}

static uint8_t motor_bus_x42s_reply_matches(uint8_t addr, uint8_t func, uint8_t code)
{
    return phase == BUS_REPLY && !reply_matched &&
        motor_bus_reply_matches(transfer.address, transfer.function, addr, func,
            code, transfer.reply != REPLY_QUERY, HAL_GetTick(), transfer.deadline);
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
            if (z_flight && transfer.reply == REPLY_QUERY &&
                frame_buf[1] == transfer.function)
                z_capture(frame_buf, angle_tenths);
            reply_matched = 1U;
            reply_result = (frame_buf[1] == transfer.function &&
                (transfer.reply == REPLY_QUERY || frame_buf[2] == 0x02U))
                ? HAL_OK : HAL_ERROR;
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
            else if (func == X42S_READ_HOMING_STATUS)
            {
                cache_store_homing_status(addr, frame_buf[2]);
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

static uint8_t bus_gap_elapsed(uint32_t now)
{
    return (int32_t)(now - next_control_ms) >= 0 &&
        (!have_tx_end ||
         (uint32_t)(DWT->CYCCNT - last_tx_cycles) >=
             MOTOR_BUS_FRAME_GAP_US * (SystemCoreClock / 1000000U));
}

static void finish_transfer(HAL_StatusTypeDef result, uint32_t now)
{
    mark_bus_end();
    phase = BUS_IDLE;
    if (z_flight) z_finish(result, now);
    uint8_t addr = transfer.address;
    if (arm_addr(addr) && arm_box[addr].flight) {
        uint32_t key = __get_PRIMASK();
        __disable_irq();
        arm_box[addr].flight = 0U;
        if (transfer.function == X42S_STOP) {
            arm_box[addr].stops = result == HAL_OK ? 0U : (uint8_t)(arm_box[addr].stops - 1U);
        } else if (arm_box[addr].active && !arm_box[addr].failed) {
            if (result == HAL_OK) {
                arm_box[addr].consec_fail = arm_box[addr].lock_retries = 0U;
                arm_box[addr].streaming = transfer.function == X42S_VELOCITY;
                arm_box[addr].pending = 0U;
            } else if (transport_fault || tx_quarantined ||
                       ++arm_box[addr].consec_fail >= ARM_ACK_FAIL_LIMIT) {
                r_inhibit(addr);
            } else if (transfer.function == X42S_VELOCITY) {
                /* A lost ACK does not mean F6 was not executed. Keep the
                 * watchdog armed, but only the next fresh sample may go out. */
                arm_box[addr].streaming = 1U;
                arm_box[addr].pending = 0U;
            } else if (transfer.function == X42S_TRAJECTORY_POSITION &&
                       ++arm_box[addr].lock_retries < ARM_ACK_FAIL_LIMIT) {
                /* FD is absolute. Retry the identical mailbox after quiet. */
                arm_box[addr].pending = 1U;
            } else {
                r_inhibit(addr);
            }
        }
        __set_PRIMASK(key);
    }
    if (transfer.reply == REPLY_QUERY) {
        if (transfer.active_query) {
            uint32_t key = __get_PRIMASK();
            __disable_irq();
            uint32_t bit = 1UL << addr;
            if (result == HAL_OK) {
                arm_prefer_status[addr-ARM_Z_MOTOR_ADDR] = transfer.function == X42S_READ_POSITION;
            } else if (arm_box[addr].active && !arm_box[addr].failed &&
                       arm_box[addr].poll_ms && !arm_box[addr].retried &&
                       !((pending_position_mask | pending_status_mask) & bit) &&
                       (int32_t)(arm_box[addr].poll_at-now) > 2) {
                /* One spare-slot retry. Preserve the other type's next slot
                 * even if one feedback channel is permanently absent. */
                arm_box[addr].retried = 1U;
                if (transfer.function == X42S_READ_POSITION) pending_position_mask |= bit;
                else pending_status_mask |= bit;
            }
            __set_PRIMASK(key);
        }
        if (result != HAL_OK) {
            ++query_timeout_count;
            uint8_t address = transfer.address;
            /* Keep the diagnostics, but never starve a live position loop.
             * Serialize with arm_begin so a late idle miss cannot re-arm it. */
            uint32_t key = __get_PRIMASK();
            __disable_irq();
            if (!(arm_addr(address) && arm_box[address].active) &&
                ++addr_timeout_count[address] >= MOTOR_BUS_OFFLINE_MISS_LIMIT) {
                addr_timeout_count[address] = 0U;
                addr_offline_until_ms[address] = now + MOTOR_BUS_OFFLINE_BACKOFF_MS;
            }
            __set_PRIMASK(key);
        }
    } else if (result != HAL_OK) {
        ++tx_failed;
        if (!transfer.chassis && is_motion_command(transfer.function) &&
            ++motion_fail_count[transfer.address] >= 3U) {
            motion_fail_count[transfer.address] = 0U;
            set_address_motion_blocked(transfer.address);
        }
    }
    if (transfer.chassis) motor_bus_chassis_frame_done(result, now);
}

static uint8_t start_transfer(const uint8_t *frame, uint16_t length,
                              reply_kind_t reply, uint8_t chassis,
                              motor_bus_x42s_start_guard_t guard)
{
    uint32_t now = HAL_GetTick();
    uint8_t function = frame[1];
    uint8_t address = function == X42S_SYNC ? MOTOR_BUS_X42S_SYNC_ACK_ADDR : frame[0];
    uint8_t stop_now = (function == X42S_STOP && frame[3] == X42S_EXECUTE_NOW) ||
                       function == X42S_ABORT_HOMING;
    if (phase != BUS_IDLE || tx_quarantined || !bus_gap_elapsed(now) ||
        (!stop_now && (rx_restart_req || transport_fault)) ||
        motor_bus_is_quiet(&quiet[address], now)) return 0U;

    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint8_t live_arm = arm_addr(address) && (arm_box[address].active || arm_box[address].stops);
    /* Leave one final gap between the last arm FE and a new wheel group. */
    if (chassis && last_arm_transfer && !arm_gap_elapsed()) {
        __set_PRIMASK(irq);
        return 0U;
    }
    /* Recheck with interrupts masked, including the generic query path.
     * Wheel preloads and sync always retain the original gap. */
    if ((!chassis && (live_arm || (motor_bus_chassis_stopped() && arm_traffic())) && !arm_gap_elapsed()) ||
        (guard != NULL && !guard()) ||
        (safety_is_estop() && !stop_now && reply != REPLY_QUERY) ||
        (rx_restart_req && !stop_now)) {
        __set_PRIMASK(irq);
        return 0U;
    }
    memcpy(dma_frame, frame, length);
    tx_done = tx_error = tx_abort_done = 0U;
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart3, dma_frame, length);
    if (status == HAL_OK) {
        transfer.address = address;
        transfer.function = function;
        transfer.chassis = chassis;
        last_arm_transfer = live_arm;
        transfer.active_query = reply == REPLY_QUERY && live_arm && arm_box[address].active &&
            (function == X42S_READ_POSITION || function == X42S_READ_STATUS);
        transfer.reply = reply;
        transfer.deadline = now + MOTOR_BUS_TX_TIMEOUT_MS;
        phase = BUS_TX;
    }
    __set_PRIMASK(irq);
    if (status != HAL_OK) {
        /* The sole TX owner should never see BUSY with no transfer active. */
        transport_fault = 1U;
        ++tx_failed;
        if (chassis) motor_bus_chassis_frame_done(HAL_ERROR, now);
    }
    return 1U;
}

uint8_t motor_bus_x42s_start_chassis(const uint8_t *frame, uint16_t length,
                                    uint8_t require_ack,
                                    motor_bus_x42s_start_guard_t guard)
{
    return start_transfer(frame, length,
                          require_ack ? REPLY_REQUIRED : REPLY_OPTIONAL,
                          1U, guard);
}

static HAL_StatusTypeDef motor_bus_x42s_send_query(uint8_t address, uint8_t func)
{
    const uint8_t frame[3] = {address, func, X42S_FRAME_END};
    if (!start_transfer(frame, sizeof(frame), REPLY_QUERY, 0U, NULL) ||
        phase != BUS_TX) return HAL_BUSY;
    return HAL_OK;
}

/* 地址是否处于离线退避期 */
static uint8_t addr_is_offline(uint8_t addr, uint32_t now_ms)
{
    if (arm_addr(addr) && arm_box[addr].active) return 0U;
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
        if (arm_addr(addr) && arm_box[addr].active) continue;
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
    static uint8_t rr_next[3] = {1U, 1U, 1U};
    static const uint8_t functions[3] = {
        X42S_READ_POSITION, X42S_READ_STATUS, X42S_READ_HOMING_STATUS
    };
    volatile uint32_t *requests[3] = {
        &pending_position_mask, &pending_status_mask, &pending_homing_mask
    };
    uint32_t primask = __get_PRIMASK();
    uint8_t found = 0U;
    __disable_irq();
    for (unsigned i = 0; i < 3U && !found; ++i) {
        uint8_t index = (uint8_t)((next + i) % 3U);
        uint32_t mask = *requests[index];
        found = take_pending_from(&mask, &rr_next[index], functions[index], address, func, now_ms);
        *requests[index] = mask;
        if (found) next = (uint8_t)((index + 1U) % 3U);
    }
    __set_PRIMASK(primask);
    return found;
}

static HAL_StatusTypeDef send_frame_async(const uint8_t *frame, uint16_t length)
{
    motor_bus_x42s_tx_item_t item;
    if (__get_IPSR() != 0U || tx_queue == NULL || tx_task_id == NULL ||
        frame == NULL || length < 3U || length > MOTOR_BUS_MAX_FRAME_SIZE ||
        frame[0] == 0U || frame[0] > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    if (frame[1] != X42S_STOP && frame[1] != X42S_ABORT_HOMING &&
        (transport_fault || (is_motion_command(frame[1]) && address_motion_blocked(frame[0]))))
        return HAL_ERROR;
    if (frame[0] == ARM_Z_MOTOR_ADDR) {
        if (zb.active) return z_submit(frame, length);
        if (z_stop_tries && frame[1] != X42S_STOP) return HAL_BUSY;
    }
    if (arm_addr(frame[0]) && is_motion_command(frame[1])) {
        /* Only motor_bus_arm_lock may submit motion while FD owns the axis. */
        if (arm_box[frame[0]].active || arm_box[frame[0]].stops) return HAL_BUSY;
    }
    item.z_generation = z_generation;
    memcpy(item.data, frame, length);
    item.length = length;
    item.queued_ms = HAL_GetTick();
    if (osMessageQueuePut(tx_queue, &item, 0U, 0U) != osOK) {
        ++queue_full;
        return HAL_BUSY;
    }
    motor_bus_x42s_wake_task();
    return HAL_OK;
}

static void service_tx(uint32_t now)
{
    if (phase == BUS_TX_ABORT) {
        if (tx_abort_done || !motor_bus_before(now, transfer.deadline)) {
            if (!tx_abort_done) tx_quarantined = transport_fault = 1U;
            finish_transfer(HAL_ERROR, now);
        }
        return;
    }
    if (phase != BUS_TX) return;
    if (tx_error || (!tx_done && !motor_bus_before(now, transfer.deadline))) {
        phase = BUS_TX_ABORT;
        transfer.deadline = now + MOTOR_BUS_TX_TIMEOUT_MS;
        if (HAL_UART_AbortTransmit_IT(&huart3) != HAL_OK) {
            tx_quarantined = transport_fault = 1U;
            finish_transfer(HAL_ERROR, now);
        }
        return;
    }
    if (!tx_done) return;

    ++tx_completed;
    last_tx_cycles = query_sent_cycles = tx_done_cycles;
    have_tx_end = 1U;
    uint8_t function = transfer.function;
    if (function == X42S_TRAJECTORY_POSITION) ++fd_sent_count;
    if (function == 0x0AU) ++clear_sent_count;
    if (transfer.chassis) {
        /* Allow the original bus turnaround after every wheel command. */
        next_control_ms = tx_done_ms + MOTOR_BUS_X42S_SYNC_GAP_MS + 1U;
        if (function == X42S_SYNC && motor_bus_before(next_query_ms, next_control_ms))
            next_query_ms = next_control_ms;
    }
    uint32_t window = transfer.reply == REPLY_REQUIRED ? MOTOR_BUS_CONTROL_ACK_MS :
        transfer.chassis ? MOTOR_BUS_X42S_SYNC_GAP_MS + 1U : MOTOR_BUS_REPLY_TIMEOUT_MS;
    if (transfer.active_query && !motor_bus_chassis_moving()) window = ARM_QUERY_TIMEOUT_MS;
    transfer.deadline = tx_done_ms + window;
    reply_matched = 0U;
    phase = BUS_REPLY;
}

static void service_reply(uint32_t now)
{
    if (phase != BUS_REPLY) return;
    if (reply_matched) {
        if (reply_result == HAL_OK &&
            (transfer.function == X42S_STOP || is_motion_command(transfer.function))) {
            clear_address_motion_blocked(transfer.address);
            motion_fail_count[transfer.address] = 0U;
        }
        finish_transfer(reply_result, now);
    } else if (rx_restart_req || !motor_bus_before(now, transfer.deadline)) {
        rx_frame_used = 0U;
        if (transfer.reply == REPLY_OPTIONAL && !rx_restart_req) {
            if (transfer.chassis) ++optional_ack_misses;
            finish_transfer(HAL_OK, now);
        } else {
            if (transfer.reply == REPLY_REQUIRED)
                motor_bus_begin_quiet(&quiet[transfer.address], now, MOTOR_BUS_CONTROL_ACK_MS);
            finish_transfer(HAL_TIMEOUT, now);
        }
    }
}

static void recover_rx(uint32_t now)
{
    if (!rx_restart_req || tx_quarantined) return;
    if (rx_aborting) {
        if (rx_abort_done) {
            rx_aborting = 0U;
            (void)motor_bus_x42s_start_rx_dma();
        } else if (!motor_bus_before(now, rx_abort_deadline)) {
            transport_fault = 1U;
        }
    } else if ((int32_t)(now - rx_retry_ms) >= 0) {
        rx_dma_armed = 0U;
        rx_abort_done = 0U;
        rx_aborting = 1U;
        rx_retry_ms = now + MOTOR_BUS_RX_RETRY_MS;
        rx_abort_deadline = now + MOTOR_BUS_TX_TIMEOUT_MS;
        if (HAL_UART_AbortReceive_IT(&huart3) != HAL_OK) rx_aborting = 0U;
    }
}

static uint8_t service_z_bus(void)
{
    static const uint8_t reads[] = {
        X42S_READ_STATUS, X42S_READ_POSITION, X42S_READ_RPM, X42S_READ_PHASE_CURRENT
    };
    uint8_t local[X42S_STOP_SIZE] = {ARM_Z_MOTOR_ADDR, 0U, X42S_FRAME_END};
    const uint8_t *frame = local;
    uint8_t len = 3U;
    reply_kind_t kind = REPLY_REQUIRED;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    /* Do not wait for the next 10 ms arm tick after a status fault. */
    if (zb.active && (zb.fb.bad_flags || zb.fb.failed || safety_is_estop() ||
        (uint32_t)(now - zb.feed_ms) >= 100U))
        z_inhibit();
    if (motor_bus_is_quiet(&quiet[ARM_Z_MOTOR_ADDR], now)) {
        __set_PRIMASK(key);
        return 0U;
    }
    if (z_stop_tries) {
        motor_bus_stop_frame(local, ARM_Z_MOTOR_ADDR, X42S_EXECUTE_NOW);
        len = X42S_STOP_SIZE;
    } else if (!zb.active || zb.fb.failed || zb.fb.bad_flags) {
        __set_PRIMASK(key);
        return 0U;
    } else if (zb.fb.command_pending) {
        frame = zb.frame;
        len = zb.length;
    } else {
        if (!zb.step && motor_bus_before(now, zb.next_ms)) {
            __set_PRIMASK(key);
            return 0U;
        }
        local[1] = reads[zb.step];
        kind = REPLY_QUERY;
    }
    if (start_transfer(frame, len, kind, 0U, NULL)) {
        if (phase == BUS_TX) {
            z_flight_epoch = z_epoch;
            z_flight = 1U;
            if (kind == REPLY_QUERY) {
                ++query_sent_count;
                if (zb.step == 0U) {
                    ++zb.group_seq;
                    zb.start_ms = now;
                    zb.next_ms = now + ARM_Z_SEEK_SAMPLE_MS;
                }
            }
        } else if (z_stop_tries) {
            --z_stop_tries;
        } else {
            zb.fb.failed = 1U;
        }
    }
    __set_PRIMASK(key);
    return 1U;
}

/* The single DMA owner visits all emergency slots before ordinary feeds.
 * Each mailbox holds exactly one unacknowledged command. */
static uint8_t service_arm_bus(void)
{
    static unsigned cursor;
    const uint8_t ids[] = {ARM_Z_MOTOR_ADDR, ARM_X_MOTOR_ADDR, ARM_R_MOTOR_ADDR};
    for (unsigned pass=0; pass<2; ++pass) {
        /* Anchor R's first sample to the 20 ms grid when a simultaneous
         * FD is ready. All emergency mailboxes still precede it. */
        if (pass && arm_box[ARM_R_MOTOR_ADDR].pending &&
            arm_box[ARM_R_MOTOR_ADDR].frame[1]==X42S_VELOCITY) cursor=2U;
        for (unsigned k=0; k<3; ++k) {
            const unsigned i=(cursor+k)%3U;
            const uint8_t addr=ids[i];
            uint8_t stop[X42S_STOP_SIZE];
            uint32_t key = __get_PRIMASK();
            __disable_irq();
            /* start_transfer suspends non-stop work during an RX restart.
             * Keep FE, transport faults and the feed watchdog live. */
            if (arm_box[addr].active && (motor_bus_chassis_moving() || safety_is_estop() || transport_fault ||
                ((arm_box[addr].pending || arm_box[addr].streaming) && (uint32_t)(HAL_GetTick()-arm_box[addr].feed_ms) >= R_FEED_TIMEOUT_MS)))
                r_inhibit(addr);
            uint8_t work = pass ? (arm_box[addr].pending || arm_box[addr].stops) : arm_box[addr].stops;
            if (work) {
                const uint8_t *frame = arm_box[addr].frame;
                uint8_t len = arm_box[addr].len;
                if (arm_box[addr].stops) {
                    motor_bus_stop_frame(stop, addr, X42S_EXECUTE_NOW);
                    frame = stop;
                    len = X42S_STOP_SIZE;
                }
                if (arm_gap_elapsed() && start_transfer(frame, len, REPLY_REQUIRED, 0U, NULL)) {
                    cursor = (i+1U)%3U;
                    if (phase == BUS_TX) arm_box[addr].flight = 1U;
                    else if (arm_box[addr].stops) --arm_box[addr].stops;
                    else r_inhibit(addr);
                }
            }
            __set_PRIMASK(key);
            if (work) return 1U;
        }
    }
    return 0U;
}


static uint8_t service_control_queue(uint32_t now)
{
    if (!have_queued && osMessageQueueGet(tx_queue, &queued, NULL, 0U) == osOK)
        have_queued = 1U;
    if (!have_queued) return 0U;
    uint8_t function = queued.data[1];
    if (queued.data[0] == ARM_Z_MOTOR_ADDR &&
        (zb.active || queued.z_generation != z_generation)) {
        have_queued = 0U; /* displaced by HOME or by an abort */
    } else if (arm_addr(queued.data[0]) && is_motion_command(function) &&
               (arm_box[queued.data[0]].active || arm_box[queued.data[0]].stops)) {
        have_queued = 0U; /* no stale R jog may follow a stream or its stop */
    } else if (is_motion_command(function) &&
        (uint32_t)(now - queued.queued_ms) > MOTOR_BUS_MOTION_MAX_AGE_MS) {
        ++stale_motion;
        have_queued = 0U;
    } else if (function != X42S_STOP && function != X42S_ABORT_HOMING &&
               (safety_is_estop() || transport_fault ||
                (is_motion_command(function) && address_motion_blocked(queued.data[0])))) {
        have_queued = 0U;
    } else if (start_transfer(queued.data, queued.length, REPLY_OPTIONAL, 0U, NULL)) {
        have_queued = 0U;
    }
    return 1U;
}

static void service_bus(void)
{
    uint32_t now = HAL_GetTick();
    service_tx(now);
    motor_bus_x42s_parse_rx();
    service_reply(now);
    recover_rx(now);
    if (transport_fault && !transport_fault_reported && phase == BUS_IDLE) {
        transport_fault_reported = 1U;
        motor_bus_chassis_transport_fault();
    }
    schedule_arm_feedback(now);
    if (phase != BUS_IDLE || tx_quarantined) return;
    /* Revoke a stream at a standing start before the first wheel group.
     * A moving chassis (including an active sync group) retains priority. */
    if ((arm_box[ARM_Z_MOTOR_ADDR].active || arm_box[ARM_X_MOTOR_ADDR].active ||
         arm_box[ARM_R_MOTOR_ADDR].active || arm_box[ARM_Z_MOTOR_ADDR].stops ||
         arm_box[ARM_X_MOTOR_ADDR].stops || arm_box[ARM_R_MOTOR_ADDR].stops) &&
        motor_bus_chassis_stopped() && (motor_bus_chassis_moving() || safety_is_estop()) &&
        service_arm_bus()) return;
    if (motor_bus_chassis_service(now)) return;
    if ((z_stop_tries || zb.active) && service_z_bus()) return;
    if (service_arm_bus()) return;
    if (service_control_queue(now)) return;
    /* A typical 0.8 ms reply plus 2 ms turnaround must fit before the
     * next 50 Hz setpoint. Never hold off a stop, nor reserve a stale slot. */
    if (arm_box[ARM_R_MOTOR_ADDR].streaming) {
        uint32_t since = now - arm_box[ARM_R_MOTOR_ADDR].feed_ms;
        if (since >= 18U && since < 20U) return;
    }
    /* There is no wheel preload to protect at rest. Keep the full
     * turnaround gap and the original deadline guard while driving. */
    /* With no initialized wheels a supervised profile has no preload
     * deadline. Keep the original guard for manual traffic. */
    uint8_t bench = !motor_bus_chassis_ready() && !motor_bus_chassis_moving() &&
        (arm_box[ARM_Z_MOTOR_ADDR].poll_ms || arm_box[ARM_X_MOTOR_ADDR].poll_ms ||
         arm_box[ARM_R_MOTOR_ADDR].poll_ms);
    uint8_t shared = motor_bus_chassis_stopped() && arm_traffic() && !arm_box[ARM_R_MOTOR_ADDR].streaming;
    if (!(shared && (int32_t)(now-next_query_ms) >= 4) &&
        bus_gap_elapsed(now) && arm_gap_elapsed() && (bench || motor_bus_chassis_stopped() ||
        (int32_t)(next_query_ms-now) >= (int32_t)MOTOR_BUS_REPLY_TIMEOUT_MS)) {
        static unsigned cursor;
        const uint8_t ids[] = {ARM_Z_MOTOR_ADDR, ARM_X_MOTOR_ADDR, ARM_R_MOTOR_ADDR};
        for (unsigned k=0; k<3; ++k) {
            unsigned i=(cursor+k)%3U;
            uint8_t addr=ids[i];
            uint32_t bit=1UL<<addr;
            /* Keep the rotating arm's Z witness live even if another
             * feedback channel is repeatedly timing out. */
            uint8_t witness = addr==ARM_Z_MOTOR_ADDR && !arm_box[addr].active &&
                arm_box[ARM_R_MOTOR_ADDR].active && !zb.active;
            /* An outstanding FD invalidates the old pair. Start polling
             * with a single position slot on the arm task's ACK transition. */
            if (arm_box[addr].poll_ms && arm_box[addr].wait_ack) continue;
            if (!witness && (!arm_box[addr].active || arm_box[addr].failed)) continue;
            /* A zero backoff is not a deadline after the tick rollover. */
            if (addr_offline_until_ms[addr] && addr_is_offline(addr, now)) continue;
            uint8_t pos=(pending_position_mask & bit)!=0U;
            uint8_t status=!witness && (pending_status_mask & bit)!=0U;
            if (!pos && !status) continue;
            if (status && arm_prefer_status[i]) pos=0U;
            if (motor_bus_is_quiet(&quiet[addr], now)) continue;
            if (motor_bus_x42s_send_query(addr, pos ? X42S_READ_POSITION : X42S_READ_STATUS) != HAL_OK) break;
            uint32_t key=__get_PRIMASK();
            __disable_irq();
            if (pos) pending_position_mask &= ~bit;
            else pending_status_mask &= ~bit;
            __set_PRIMASK(key);
            cursor=(i+1)%3;
            ++query_sent_count;
            return;
        }
    }
    if ((bench || motor_bus_chassis_stopped()) && arm_traffic() && !arm_gap_elapsed()) return;
    /* During acquisition, absent wheels must not consume the recovery
     * slots of a profile which has never received its first pair. */
    if (bench) {
        for (uint8_t addr=ARM_Z_MOTOR_ADDR; addr<=ARM_R_MOTOR_ADDR; ++addr)
            if (arm_box[addr].poll_ms && (!axis_cache[addr].position_valid ||
                !axis_cache[addr].status_valid)) return;
    }
    if (!bus_gap_elapsed(now) || (int32_t)(now - next_query_ms) < 0 ||
        transport_fault || rx_restart_req) return;

    uint8_t address, function;
    uint8_t sent = 0U;
    if ((int32_t)(now - next_rpm_ms) >= 0) sent = query_wheel_rpm(now);
    if (!sent) {
        if (take_pending_query(&address, &function, now))
            sent = motor_bus_x42s_send_query(address, function) == HAL_OK;
#if MOTOR_BUS_DRIVE_QUERY_MS < MOTOR_BUS_QUERY_PERIOD_MS
        else if (motor_bus_chassis_stopped())
#else
        else
#endif
            sent = query_wheel_rpm(now);
    }
    if (sent) ++query_sent_count;
    /* No query is allowed during preload/sync, ACK or turnaround. A
     * 10 ms spacing here would starve the arm and health polls at 30 ms. */
    if (shared && now-next_query_ms < MOTOR_BUS_QUERY_PERIOD_MS)
        next_query_ms += MOTOR_BUS_QUERY_PERIOD_MS;
    else next_query_ms = now + (motor_bus_chassis_stopped() ?
                           MOTOR_BUS_QUERY_PERIOD_MS : MOTOR_BUS_DRIVE_QUERY_MS);
}

void motor_bus_x42s_wake_task(void)
{
    if (tx_task_id != NULL) (void)osThreadFlagsSet(tx_task_id, MOTOR_BUS_WAKE_FLAG);
}

HAL_StatusTypeDef motor_bus_x42s_transport_init(void)
{
    motor_bus_x42s_dwt_init();
    have_bus_end = last_arm_transfer = 0U;
    memset(arm_prefer_status, 0, sizeof(arm_prefer_status));
    feedback_enabled = MOTOR_BUS_FEEDBACK_ENABLE != 0U;
    next_control_ms = next_query_ms = next_rpm_ms = HAL_GetTick();
    if (tx_queue == NULL)
        tx_queue = osMessageQueueNew(MOTOR_BUS_TX_QUEUE_LENGTH, sizeof(motor_bus_x42s_tx_item_t), NULL);
    if (tx_queue == NULL) return HAL_ERROR;
    return motor_bus_x42s_start_rx_dma() ? HAL_OK : HAL_ERROR;
}

void motor_bus_x42s_task(void *argument)
{
    (void)argument;
    tx_task_id = osThreadGetId();
    for (;;) {
        safety_beat(SAFETY_BEAT_MOTOR_BUS);
        service_bus();
        (void)osThreadFlagsWait(MOTOR_BUS_WAKE_FLAG, osFlagsWaitAny, ticks_from_ms(1U));
    }
}

void motor_bus_x42s_uart_tx_complete(void)
{
    tx_done_cycles = DWT->CYCCNT;
    tx_done_ms = HAL_GetTick();
    tx_done = 1U;
    motor_bus_x42s_wake_task();
}

void motor_bus_x42s_uart_error(void)
{
    tx_error = 1U;
    motor_bus_x42s_wake_task();
}

void motor_bus_x42s_uart_rx_error(void)
{
    rx_restart_req = 1U;
    motor_bus_x42s_wake_task();
}

void motor_bus_x42s_uart_tx_aborted(void)
{
    tx_abort_done = 1U;
    motor_bus_x42s_wake_task();
}

void motor_bus_x42s_uart_rx_aborted(void)
{
    rx_abort_done = 1U;
    motor_bus_x42s_wake_task();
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

HAL_StatusTypeDef motor_bus_x42s_request_homing_status(uint8_t address)
{
    uint32_t primask;
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    primask = __get_PRIMASK();
    __disable_irq();
    pending_homing_mask |= (1UL << address);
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

uint8_t motor_bus_x42s_get_homing_status(uint8_t address, uint8_t *flags, uint32_t *age_ms)
{
    uint32_t primask;
    uint8_t value;
    uint32_t ts;
    uint8_t valid;

    if (flags == NULL || address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    value = axis_cache[address].homing_flags;
    ts = axis_cache[address].homing_ms;
    valid = axis_cache[address].homing_valid;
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

void motor_bus_x42s_invalidate_homing_status(uint8_t address)
{
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return;
    axis_cache[address].homing_valid = 0U;
    (void)motor_bus_x42s_request_homing_status(address);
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

HAL_StatusTypeDef motor_bus_x42s_set_velocity_x10(uint8_t address, int16_t rpm_x10,
                                                uint16_t acceleration, uint8_t synchronized)
{
    uint8_t frame[X42S_VELOCITY_SIZE];
    uint32_t mag = (uint32_t)(rpm_x10 < 0 ? -(int32_t)rpm_x10 : (int32_t)rpm_x10);
    if (rpm_x10 == 0) return motor_bus_x42s_stop(address, synchronized);
    if (mag > MOTOR_BUS_X42S_MAX_RPM * 10U) mag = MOTOR_BUS_X42S_MAX_RPM * 10U;
    motor_bus_velocity_frame(frame, address, rpm_x10 < 0, (uint16_t)mag, acceleration, synchronized);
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

HAL_StatusTypeDef motor_bus_arm_lock(uint8_t addr, int32_t angle_tenths, uint16_t rpm_x10, uint16_t ramp)
{
    if (!arm_addr(addr)) return HAL_ERROR;
    uint8_t frame[X42S_POSITION_SIZE];
    if (!rpm_x10 || !ramp || rpm_x10 > MOTOR_BUS_X42S_MAX_RPM*10U ||
        address_motion_blocked(addr)) return HAL_ERROR;
    motor_bus_position_frame(frame, addr, angle_tenths, rpm_x10,
                             ramp, ramp, 1U, X42S_EXECUTE_NOW);
    return r_submit(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_r_feed(int16_t rpm_x10, uint16_t ramp)
{
    uint8_t frame[X42S_VELOCITY_SIZE];
    uint16_t mag = (uint16_t)(rpm_x10 < 0 ? -(int32_t)rpm_x10 : rpm_x10);
    if (!ramp || mag > MOTOR_BUS_X42S_MAX_RPM*10U || address_motion_blocked(ARM_R_MOTOR_ADDR))
        return HAL_ERROR;
    motor_bus_velocity_frame(frame, ARM_R_MOTOR_ADDR, rpm_x10 < 0, mag, ramp, X42S_EXECUTE_NOW);
    return r_submit(frame, sizeof(frame));
}

/* A lost velocity ACK also clears pending. Do not release that stream on
 * a cached position alone. Only the arm owner calls this after submitting
 * its terminal zero. Keep active/polling until the measured dwell passes. */
HAL_StatusTypeDef motor_bus_r_confirm_zero(void)
{
    const uint8_t addr = ARM_R_MOTOR_ADDR;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef status = motor_bus_arm_ready(addr);
    if (status == HAL_OK) {
        const uint8_t *frame = arm_box[addr].frame;
        if (!arm_box[addr].streaming || arm_box[addr].flight ||
            arm_box[addr].len != X42S_VELOCITY_SIZE ||
            frame[1] != X42S_VELOCITY || frame[5] || frame[6])
            status = HAL_ERROR;
        else if (arm_box[addr].consec_fail)
            status = HAL_BUSY; /* request a fresh zero, watchdog remains live */
        else
            arm_box[addr].streaming = 0U;
    }
    __set_PRIMASK(key);
    return status;
}

/* Existing R entry points remain ABI-compatible. */
HAL_StatusTypeDef motor_bus_r_begin(void) { return motor_bus_arm_begin(ARM_R_MOTOR_ADDR); }
HAL_StatusTypeDef motor_bus_r_ready(void) { return motor_bus_arm_ready(ARM_R_MOTOR_ADDR); }
uint8_t motor_bus_r_cancel(void) { return motor_bus_arm_cancel(ARM_R_MOTOR_ADDR); }
HAL_StatusTypeDef motor_bus_r_end(uint8_t abort_motion) { return motor_bus_arm_end(ARM_R_MOTOR_ADDR, abort_motion); }
HAL_StatusTypeDef motor_bus_r_lock(int32_t angle, uint16_t rpm, uint16_t ramp)
{
    return motor_bus_arm_lock(ARM_R_MOTOR_ADDR, angle, rpm, ramp);
}

HAL_StatusTypeDef motor_bus_z_backoff_absolute(int32_t target, uint16_t rpm_x10)
{
    uint8_t frame[X42S_POSITION_SIZE];
    if (!zb.active || !rpm_x10 || rpm_x10 > MOTOR_BUS_X42S_MAX_RPM * 10U) return HAL_ERROR;
    motor_bus_position_frame(frame, ARM_Z_MOTOR_ADDR, target, rpm_x10,
        ARM_Z_SEEK_ACCEL_RPM_S, ARM_Z_SEEK_ACCEL_RPM_S, 1U, X42S_EXECUTE_NOW);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_stop(uint8_t address, uint8_t synchronized)
{
    uint8_t frame[X42S_STOP_SIZE];
    motor_bus_stop_frame(frame, address, synchronized);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_set_homing_params(uint8_t address, uint8_t save,
                                                   uint8_t mode, uint8_t dir,
                                                   uint16_t vel_rpm, uint32_t timeout_ms,
                                                   uint16_t stall_vel_rpm, uint16_t stall_ma,
                                                   uint16_t stall_ms, uint8_t power_on_home)
{
    uint8_t frame[X42S_HOMING_PARAMS_SIZE];
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    motor_bus_homing_params_frame(frame, address, save, mode, dir, vel_rpm,
                                  timeout_ms, stall_vel_rpm, stall_ma, stall_ms,
                                  power_on_home);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_start_homing(uint8_t address, uint8_t mode, uint8_t synchronized)
{
    uint8_t frame[X42S_START_HOMING_SIZE];
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    motor_bus_start_homing_frame(frame, address, mode, synchronized);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_abort_homing(uint8_t address)
{
    uint8_t frame[X42S_ABORT_HOMING_SIZE];
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    motor_bus_abort_homing_frame(frame, address);
    return send_frame_async(frame, sizeof(frame));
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
    stats->pending = tx_queue != NULL ? osMessageQueueGetCount(tx_queue) + (phase != BUS_IDLE) + have_queued : 0U;
}
