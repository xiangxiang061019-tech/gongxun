#include "motor_bus/motor_bus_x42s.h"
#include "motor_bus/motor_bus_chassis.h"
#include "safety/safety_monitor.h"
#include "arm/arm_control.h"
#include "config/config_app.h"
#include "cmsis_os2.h"
#include "usart.h"
#include <string.h>
#include "motor_bus/motor_bus_frames.h"
#include "motor_bus/motor_bus_ack.h"
#include "system/uart_dma.h"

#define MOTOR_BUS_MAX_FRAME_SIZE 24U
#define MOTOR_BUS_WAKE_FLAG (1U << 0)
#define MOTOR_BUS_RX_RETRY_MS 10U
#define MOTOR_BUS_RX_RING_SIZE 256U

static volatile uint32_t tx_failed;
static volatile uint32_t optional_ack_misses;
static volatile uint8_t transport_fault;
static volatile uint32_t motion_blocked_mask;
static volatile uint8_t feedback_enabled;
/* ============ 异步读取：按地址缓存 + 待查询请求 ============
 * 约定：只有 X42S 总线任务写缓存/清请求位，其他任务只读缓存或置请求位。
 * 这样 chassis/arm 控制任务完全不阻塞在总线上。 */
#define MOTOR_BUS_CACHE_ADDR_MAX 7U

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
    volatile int16_t rpm_x10;       /* 0x35 实测转速（0.1RPM） */
    volatile uint32_t rpm_ms;       /* 0x35 应答时刻 */
    volatile uint8_t rpm_valid;
    volatile uint8_t current_valid;
    volatile uint16_t current_ma;
    volatile uint32_t current_ms;
} motor_bus_x42s_axis_cache_t;

static motor_bus_x42s_axis_cache_t axis_cache[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
static volatile uint32_t pending_position_mask;
static volatile uint32_t pending_status_mask;
static volatile uint32_t pending_homing_mask;

typedef struct {
    uint8_t data[MOTOR_BUS_MAX_FRAME_SIZE];
    uint16_t length, generation;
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
static uart_recovery_t tx_recovery;
static uint8_t transport_fault_reported;
static volatile uint8_t rx_abort_done;
static uint8_t rx_aborting;
static uint32_t rx_abort_deadline;
static motor_bus_quiet_t quiet[MOTOR_BUS_CACHE_ADDR_MAX + 1U];
/* DMA writes a circular buffer. ISR copies increments and the bus task parses. */
SRAM_DMA uint8_t bus3_rx_dma[MOTOR_BUS_RX_DMA_SIZE];
static uint16_t rx_dma_last;
static volatile uint8_t rx_dma_armed, rx_restart_req, rx_glitch_streak;
static uint32_t rx_retry_ms;
/* Keep the first FE for every motor immediate. A failed RX must not
 * let one unacknowledged stop starve the other emergency mailboxes. */
static uint32_t fe_ms[MOTOR_BUS_CACHE_ADDR_MAX+1U],fe_cycles[MOTOR_BUS_CACHE_ADDR_MAX+1U];
static uint8_t fe_seen;
static uint8_t fe_wait(uint8_t addr,uint32_t now)
{
    if(!rx_restart_req || !(fe_seen&(1U<<addr))) return 0;
    uint32_t elapsed=now-fe_ms[addr];
    return elapsed<2U || (elapsed==2U && DWT->CYCCNT-fe_cycles[addr]<SystemCoreClock/500U);
}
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
#define ARM_ACK_FAIL_LIMIT 3U
#define ARM_BUS_TURNAROUND_US MOTOR_BUS_FRAME_GAP_US
#define ARM_QUERY_TIMEOUT_MS 8U
/* Counters advance only on a matched response or a completed timeout
 * of the required command. Never satisfy init with an unsolicited ACK. */
static volatile uint32_t init_ack[8][5];
static volatile uint32_t occupancy_peak;
static uint32_t window_ms, window_us, started_cycles;
/* TX owner only. A 10 ms control beat begins with the FL preload.
 * Keep the diagnostic window independent of this scheduling budget. */
static uint32_t beat_cycles,beat_us;
static uint8_t deferred_status,due_status;

static uint8_t loaded_beat(void)
{
    /* A queued X position read costs up to 470 us at 512 kbit/s in
     * the 100 us turnaround model. Reserve it before routine status. */
    uint32_t limit=(pending_position_mask&(1UL<<ARM_X_MOTOR_ADDR)) ? 4300U : 4800U;
    return beat_us>=limit &&
        DWT->CYCCNT-beat_cycles<(SystemCoreClock/1000U)*CHASSIS_WHEEL_UPDATE_MS &&
        motor_bus_chassis_moving();
}

uint32_t motor_bus_init_ack(uint8_t addr,uint8_t enable)
{
    return (addr<8 && enable<5) ? init_ack[addr][enable]:0;
}

uint32_t motor_bus_peak_us(void) { return occupancy_peak; }

static struct {
    uint8_t frame[X42S_POSITION_SIZE];
    volatile uint8_t active, pending, failed, stops;
    uint8_t len, flight, streaming;
    uint8_t consec_fail, lock_retries;
    uint32_t feed_ms, ack_ms, current_at, status_at, supervisor_ms;
    uint8_t watch, current;
    uint32_t poll_at;
    uint8_t poll_ms, poll_status, retried, wait_ack;
} arm_box[ARM_R_MOTOR_ADDR + 1U];

static struct { int32_t zero,pitch,height; uint8_t valid; } rotate_floor;

void motor_bus_rotation_floor(int32_t zero,int32_t pitch_cmm,int32_t height_cmm)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    rotate_floor.zero=zero;
    rotate_floor.pitch=pitch_cmm;
    rotate_floor.height=height_cmm;
    rotate_floor.valid=1U;
    __set_PRIMASK(key);
}

/* This second check runs in the DMA owner on every RX event, even if
 * ArmTask is delayed. FD invalidates the cache briefly, not the sample. */
static uint8_t rotation_unsafe(uint32_t now)
{
    motor_bus_x42s_axis_cache_t *z=&axis_cache[ARM_Z_MOTOR_ADDR];
    return rotate_floor.valid &&
       ((uint32_t)(now-z->position_ms)>250U || rotate_floor.pitch<=0 ||
        ((int64_t)z->position-rotate_floor.zero)*ARM_Z_DIR_SIGN*rotate_floor.pitch <
        (int64_t)rotate_floor.height*3600);
}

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
    uint8_t step, length, no_current, inhibited, watching;
    uint32_t last_good_ms;
    uint8_t frame[MOTOR_BUS_MAX_FRAME_SIZE];
    uint32_t next_ms, start_ms, position_ms, group_seq, feed_ms;
    int32_t position;
    uint8_t flags;
    motor_bus_z_feedback_t fb;
} zb;
/* The generic FIFO also carries X collision-home (9A) and its FD retreat.
 * A stop must revoke both even if the priority FE finishes first. */
static volatile uint16_t arm_generation[3];
static volatile uint8_t z_stop_tries;
static uint8_t z_flight;
static uint32_t z_epoch, z_flight_epoch;

static void r_inhibit(uint8_t addr)
{
    if (!arm_box[addr].failed) arm_box[addr].stops = 3U;
    arm_box[addr].watch = 0U;
    arm_box[addr].failed = 1U;
    arm_box[addr].streaming = arm_box[addr].pending = 0U;
}

void motor_bus_arm_clear(uint8_t addr)
{
    if (!arm_addr(addr)) return;
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    motion_blocked_mask &= ~(1UL<<addr);
    motion_fail_count[addr]=addr_timeout_count[addr]=0U;
    addr_offline_until_ms[addr]=0U;
    __set_PRIMASK(key);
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
        motor_bus_arm_clear(addr);
        arm_box[addr].watch = arm_box[addr].current = arm_box[addr].wait_ack = 0U;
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

void motor_bus_arm_cancel(uint8_t addr, uint8_t stop_unowned)
{
    if (!arm_addr(addr)) return;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint8_t active = arm_box[addr].active;
    ++arm_generation[addr-ARM_Z_MOTOR_ADDR];
    pending_homing_mask&=~(1UL<<addr);
    if (active) r_inhibit(addr);
    else if (stop_unowned && !arm_box[addr].stops) arm_box[addr].stops=3U;
    __set_PRIMASK(key);
    if (active || stop_unowned) motor_bus_x42s_wake_task();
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
    arm_box[addr].watch = arm_box[addr].current = 0U;
    arm_box[addr].active = 0U;
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
    return HAL_OK;
}

/* Outside the stream alternate status and position. During F6 the
 * dedicated schedule below reads position every beat and distributes
 * status slots over three beats. Do not burst on a missed deadline. */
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

/* During an arch all three encoders are witnesses, including the axes
 * already in position hold. Keep one 20 ms clock across ownership changes.
 * Three positions + one staggered status + one Z current leave room for
 * the three setpoints. Emergency slots and the 45 ms leases run first. */
static struct {
    uint32_t tick;
    uint8_t active, pos, status, slot, urgent, locks, carry;
} arch_scan;

void motor_bus_arch_schedule(uint8_t enable)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if (enable || arch_scan.active) {
        arch_scan.active=enable;
        arch_scan.tick=HAL_GetTick();
        arch_scan.pos=7U;
        arch_scan.status=1U;
        arch_scan.slot=arch_scan.urgent=arch_scan.locks=arch_scan.carry=0;
        const uint32_t mask=7UL<<ARM_Z_MOTOR_ADDR;
        pending_position_mask&=~mask;
        pending_status_mask&=~mask;
    }
    __set_PRIMASK(key);
}

void motor_bus_arm_recheck_status(uint8_t addr)
{
    if (!arm_addr(addr)) return;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (arm_box[addr].active && !arm_box[addr].failed)
    {
        arm_poll_slot(addr, 1U, HAL_GetTick());
        if (arch_scan.active) arch_scan.urgent|=(uint8_t)(1U<<(addr-ARM_Z_MOTOR_ADDR));
    }
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
}

void motor_bus_arm_monitor_current(uint8_t addr, uint8_t enable)
{
    if (!arm_addr(addr)) return;
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    arm_box[addr].current=enable;
    arm_box[addr].supervisor_ms=arm_box[addr].current_at=HAL_GetTick();
    axis_cache[addr].current_valid=0;
    __set_PRIMASK(key);
}

void motor_bus_z_renew(void)
{
    arm_box[ARM_Z_MOTOR_ADDR].supervisor_ms=HAL_GetTick();
}

uint8_t motor_bus_arm_phase(uint8_t addr, uint16_t *ma, uint32_t *age)
{
    if (!arm_addr(addr) || !ma || !age) return 0;
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    uint8_t valid=axis_cache[addr].current_valid;
    *ma=axis_cache[addr].current_ma;
    *age=HAL_GetTick()-axis_cache[addr].current_ms;
    __set_PRIMASK(key);
    return valid;
}

static void schedule_arm_feedback(uint32_t now)
{
    if (arch_scan.active) {
        uint32_t key=__get_PRIMASK();
        __disable_irq();
        const uint8_t z=ARM_Z_MOTOR_ADDR;
        if (arm_box[z].active && !arm_box[z].failed && arm_box[z].poll_ms==4U &&
            (int32_t)(now-arm_box[z].poll_at)>=0 &&
            !((pending_position_mask | pending_status_mask)&(1UL<<z)))
            arm_poll_slot(z,arm_box[z].poll_status,now);
        if ((int32_t)(now-arch_scan.tick)>=20) {
            uint32_t beats=(now-arch_scan.tick)/20U;
            arch_scan.tick+=beats*20U;
            arch_scan.urgent|=arch_scan.carry;
            arch_scan.carry=arch_scan.locks=0;
            arch_scan.pos=7U;
            arch_scan.slot=(uint8_t)((arch_scan.slot+beats)%3U);
            arch_scan.status=(uint8_t)(1U<<arch_scan.slot);
            for (uint8_t a=ARM_Z_MOTOR_ADDR; a<=ARM_R_MOTOR_ADDR; ++a) arm_box[a].retried=0U;
        }
        __set_PRIMASK(key);
        return;
    }
    for (uint8_t addr=ARM_Z_MOTOR_ADDR; addr<=ARM_R_MOTOR_ADDR; ++addr) {
        uint32_t key = __get_PRIMASK();
        __disable_irq();
        if (arm_box[addr].active && !arm_box[addr].failed && arm_box[addr].watch) {
            if ((int32_t)(now-arm_box[addr].poll_at)>=0) {
                pending_position_mask |= 1UL<<addr;
                arm_box[addr].poll_at=now+20U;
                arm_box[addr].retried=0U;
            }
            if ((int32_t)(now-arm_box[addr].status_at)>=0) {
                pending_status_mask |= 1UL<<addr;
                arm_box[addr].status_at+=60U;
                if ((int32_t)(now-arm_box[addr].status_at)>=0) arm_box[addr].status_at=now+60U;
            }
        } else if (arm_box[addr].active && !arm_box[addr].failed && arm_box[addr].poll_ms &&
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
        if (frame[1]==X42S_VELOCITY && !arm_box[addr].watch) {
            arm_box[addr].watch=1U;
            arm_box[addr].ack_ms=arm_box[addr].feed_ms;
            /* HAL_GetTick truncates a fractional millisecond. Offset the
             * recurring feedback by one tick to keep the next query out
             * of the previous 20 ms beat, including a late first feed. */
            arm_box[addr].poll_at=arm_box[addr].feed_ms+1U;
            arm_box[addr].status_at=arm_box[addr].poll_at+(addr-ARM_Z_MOTOR_ADDR)*20U;
            /* Preserve the Z/X/R status phases when a second or third axis
             * joins later (notably after the two lift-transfer gates). */
            for (uint8_t j=ARM_Z_MOTOR_ADDR;j<=ARM_R_MOTOR_ADDR;j++) {
                if (j==addr || !arm_box[j].watch) continue;
                int32_t offset=(int32_t)(arm_box[j].status_at-arm_box[addr].poll_at);
                offset=(offset%60+120+((int)addr-(int)j)*20)%60;
                arm_box[addr].status_at=arm_box[addr].poll_at+(uint32_t)offset;
                break;
            }
        }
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
    if (arm_stop_pending(ARM_AXIS_Z) || arm_box[ARM_Z_MOTOR_ADDR].active ||
        arm_box[ARM_Z_MOTOR_ADDR].stops || zb.active || z_stop_tries || tx_queue == NULL || tx_task_id == NULL ||
        transport_fault || tx_quarantined || safety_is_estop()) {
        __set_PRIMASK(key);
        return HAL_ERROR;
    }
    ++arm_generation[ARM_AXIS_Z];
    ++z_epoch;
    motor_bus_arm_clear(ARM_Z_MOTOR_ADDR);
    memset(&zb, 0, sizeof(zb));
    zb.next_ms = zb.feed_ms = HAL_GetTick();
    /* Reserve and enqueue the clear under the same lock. A higher-priority
     * MotorBusTask cannot issue 3A against the previous latched protection. */
    zb.frame[0]=ARM_Z_MOTOR_ADDR; zb.frame[1]=0x0e;
    zb.frame[2]=0x52; zb.frame[3]=X42S_FRAME_END;
    zb.length=4U;
    zb.fb.command_pending=1U;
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
        ++arm_generation[ARM_AXIS_Z];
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

/* FE is a torque-holding stop. Revoke pending and preempt queued Z traffic
 * even when a command fails before it acquires the profile mailbox. */
void motor_bus_z_hold(void)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    ++arm_generation[ARM_AXIS_Z];
    if (zb.active) z_inhibit();
    else if (arm_box[ARM_Z_MOTOR_ADDR].active) r_inhibit(ARM_Z_MOTOR_ADDR);
    else if (!arm_box[ARM_Z_MOTOR_ADDR].stops && !z_stop_tries) z_stop_tries=3U;
    __set_PRIMASK(key);
    motor_bus_x42s_wake_task();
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
         frame[1] != X42S_VELOCITY_CLIM &&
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
                zb.last_good_ms = zb.fb.sampled_ms = zb.position_ms;
                /* Near zero speed, oversample the contact window. A missed
                 * frame restarts confirmation, never the 45 ms deadline. */
                if (zb.watching && (zb.frame[1]==X42S_VELOCITY || zb.frame[1]==X42S_VELOCITY_CLIM) &&
                    zb.fb.rpm_abs_x10<=50U && zb.position_ms-zb.fb.command_ms>=ARM_Z_SEEK_RAMP_MS)
                    zb.next_ms=zb.start_ms+ARM_Z_CONFIRM_SAMPLE_MS;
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
            if (result==HAL_OK) z_stop_tries=0;
            else if (!rx_restart_req && !rx_aborting && !tx_quarantined) --z_stop_tries;
        } else if (transfer.reply != REPLY_QUERY) {
            zb.fb.command_pending = 0U;
            zb.fb.command_ms = now;
            zb.watching = (uint8_t)(result == HAL_OK &&
                (transfer.function == X42S_VELOCITY ||
                 transfer.function == X42S_VELOCITY_CLIM ||
                 transfer.function == X42S_TRAJECTORY_POSITION));
            zb.last_good_ms = now;
            zb.fb.failed = (result != HAL_OK);
            zb.next_ms = now;
        } else if (transfer.function == X42S_READ_PHASE_CURRENT) {
            /* A single dropped 27 may retry inside the lease. Never enter
             * or continue a seek with an unmonitored phase current. */
            if (result!=HAL_OK) {
                if (++zb.no_current>=3) { zb.fb.stale=1; z_inhibit(); }
                else { zb.step=0; zb.next_ms=now+1; }
            } else { zb.no_current=0; zb.step=3; }
        } else if (result != HAL_OK) {
            zb.step = 0U; /* discard the incomplete group */
            if (zb.watching) zb.next_ms=now+1U; /* bounded by the independent lease */
        } else {
            ++zb.step;
            if (zb.step==4U) zb.step=0U;
        }
    }
    __set_PRIMASK(key);
}

static volatile uint16_t query_timeout_count;
/* Dedicated storage remains valid even if a DMA abort itself fails. */
SRAM_DMA uint8_t bus3_tx_dma[MOTOR_BUS_MAX_FRAME_SIZE];
static uint32_t last_tx_cycles, next_control_ms;
static uint8_t have_tx_end, long_turnaround;
static volatile uint32_t last_bus_end_cycles, last_bus_end_ms;
static volatile uint8_t have_bus_end;

/* Called from RX IRQ and BusTask. Snapshot at the event, not the earlier
 * TX-complete time or the tick sampled before parsing the reply. */
/* TIM7 is unused by HAL (TIM14 time base). Wake at the end of the
 * receive guard, independently of 1 ms RTOS tick phase. APB1 runs HCLK/4,
 * timers run at twice PCLK1. DWT remains the authoritative final check. */
#if defined(TIM7)
void TIM7_IRQHandler(void)
{
    TIM7->SR=0U;
    motor_bus_x42s_wake_task();
}
static void gap_timer_init(void)
{
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->CR1=TIM_CR1_OPM;
    TIM7->PSC=(HAL_RCC_GetPCLK1Freq()*2U/1000000U)-1U;
    TIM7->ARR=MOTOR_BUS_FRAME_GAP_US-1U;
    TIM7->EGR=TIM_EGR_UG;
    TIM7->SR=0U;
    TIM7->DIER=TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM7_IRQn,6U,0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
}
#endif

static uint32_t current_frame_gap_us(void)
{
    return motor_bus_chassis_moving() ? MOTOR_BUS_FRAME_GAP_US : MOTOR_BUS_ARM_GAP_US;
}

static void mark_bus_end(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    last_bus_end_cycles = DWT->CYCCNT;
    last_bus_end_ms = HAL_GetTick();
    have_bus_end = 1U;
#if defined(TIM7)
    TIM7->CR1=TIM_CR1_OPM;
    TIM7->ARR=current_frame_gap_us()-1U;
    TIM7->CNT=0U;
    TIM7->SR=0U;
    TIM7->CR1=TIM_CR1_OPM | TIM_CR1_CEN;
#endif
    __set_PRIMASK(key);
}

static uint8_t arm_gap_elapsed(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint32_t gap = current_frame_gap_us();
    uint32_t age = HAL_GetTick()-last_bus_end_ms;
    uint32_t ticks = DWT->CYCCNT-last_bus_end_cycles;
    uint8_t ok = !have_bus_end || age > 1U+gap/1000U ||
                 ticks >= gap * (SystemCoreClock/1000000U);
    __set_PRIMASK(key);
    return ok;
}

static const uint8_t feedback_addresses[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
};

static uint8_t is_motion_command(uint8_t command)
{
    return command == X42S_VELOCITY || command == X42S_VELOCITY_CLIM ||
           command == X42S_TRAJECTORY_POSITION || command == X42S_START_HOMING;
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
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, bus3_rx_dma, sizeof(bus3_rx_dma)) == HAL_OK) return 1U;
    rx_dma_armed = 0U;
    rx_restart_req = 1U;
    return 0U;
}

void motor_bus_x42s_rx_event(void)
{
    if (rx_dma_armed && !rx_restart_req) {
        uint16_t pos = (uint16_t)((sizeof(bus3_rx_dma) - __HAL_DMA_GET_COUNTER(huart3.hdmarx)) % sizeof(bus3_rx_dma));
        if (rx_dma_last != pos) mark_bus_end();
        while (rx_dma_last != pos) {
            uint16_t next = (uint16_t)((rx_head + 1U) % MOTOR_BUS_RX_RING_SIZE);
            if (next == rx_tail) {
                transport_fault = 1U;
                rx_restart_req = 1U;
                break;
            }
            rx_ring[rx_head] = bus3_rx_dma[rx_dma_last];
            rx_dma_last = (uint16_t)((rx_dma_last + 1U) % sizeof(bus3_rx_dma));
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
        rx_glitch_streak = 0U;
        addr_timeout_count[frame_buf[0]]=0;
        addr_offline_until_ms[frame_buf[0]]=0;
        if (matches)
        {
            if (z_flight && transfer.reply == REPLY_QUERY &&
                frame_buf[1] == transfer.function)
                z_capture(frame_buf, angle_tenths);
            if (transfer.reply!=REPLY_QUERY && frame_buf[2]==0xE2U)
                motor_bus_begin_quiet(&quiet[transfer.address],HAL_GetTick(),20U);
            reply_matched = 1U;
            reply_result = (frame_buf[1] == transfer.function &&
                (transfer.reply == REPLY_QUERY || frame_buf[2] == 0x02U))
                ? HAL_OK : HAL_ERROR;
        }

        {
            uint8_t addr = frame_buf[0];
            uint8_t func = frame_buf[1];

            if (!matches && (arm_addr(addr) || (addr<=4U && func!=X42S_READ_RPM))) continue;
            if (func == X42S_READ_PHASE_CURRENT) {
                axis_cache[addr].current_ma=(uint16_t)((uint16_t)frame_buf[2]<<8 | frame_buf[3]);
                axis_cache[addr].current_ms=HAL_GetTick();
                axis_cache[addr].current_valid=1;
            }
            else if (func == X42S_READ_POSITION)
            {
                cache_store_position(addr, angle_tenths);
                if (addr==ARM_X_MOTOR_ADDR) arm_travel_x_feedback(angle_tenths);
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
                        motor_bus_chassis_observe_rpm(i,magnitude,axis_cache[addr].rpm_ms);
                        break;
                    }
                }
            }

        }
    }
}

static uint8_t bus_gap_elapsed(uint32_t now)
{
    if (!arm_gap_elapsed() || motor_bus_before(now,next_control_ms)) return 0U;
    if (!have_tx_end) return 1U;
    const uint32_t per_us=SystemCoreClock/1000000U;
    const uint32_t elapsed=DWT->CYCCNT-last_tx_cycles;
    const uint32_t guard=long_turnaround ? MOTOR_BUS_SYNC_GUARD_US :
                         current_frame_gap_us();
    if (elapsed>=guard*per_us) return 1U;
#if defined(TIM7)
    /* HAL_GetTick() may cross a millisecond just after TC. Finish the
     * fractional part by interrupt, without a busy wait or rounding down. */
    {
        uint32_t key=__get_PRIMASK();
        __disable_irq();
        if (!(TIM7->CR1 & TIM_CR1_CEN)) {
            TIM7->ARR=guard-elapsed/per_us;
            TIM7->CNT=0U;
            TIM7->SR=0U;
            TIM7->CR1=TIM_CR1_OPM|TIM_CR1_CEN;
        }
        __set_PRIMASK(key);
    }
#endif
    return 0U;
}

static void finish_transfer(HAL_StatusTypeDef result, uint32_t now)
{
    /* On a missing ACK, the original TX guard has already elapsed. */
    /* The RX event has already timestamped the last byte. Do not add parser latency to TIM7. */
    phase = BUS_IDLE;
    uint32_t cost=(DWT->CYCCNT-started_cycles)/(SystemCoreClock/1000000U)+MOTOR_BUS_FRAME_GAP_US;
    if (now-window_ms>=CHASSIS_TASK_PERIOD_MS) { window_ms=now; window_us=0; }
    window_us+=cost;
    beat_us+=cost;
    if (window_us>occupancy_peak) occupancy_peak=window_us;
    if (arm_addr(transfer.address) && transfer.reply==REPLY_REQUIRED &&
        (transfer.function==0x0EU || transfer.function==X42S_ENABLE ||
         transfer.function==X42S_SET_MODE ||
         transfer.function==X42S_SET_HOMING_PARAMS || transfer.function==X42S_START_HOMING)) {
        unsigned kind=transfer.function==X42S_SET_HOMING_PARAMS ? 2U :
                      transfer.function==X42S_START_HOMING ? 3U :
                      transfer.function==X42S_SET_MODE ? 4U : transfer.function==X42S_ENABLE;
        volatile uint32_t *ack=&init_ack[transfer.address][kind];
        *ack=((*ack & ~3UL)+4U) | (result==HAL_OK ? 1U:2U);
    }
    if (z_flight) z_finish(result, now);
    uint8_t addr = transfer.address;
    if (arm_addr(addr) && arm_box[addr].flight) {
        uint32_t key = __get_PRIMASK();
        __disable_irq();
        arm_box[addr].flight = 0U;
        if (transfer.function == X42S_STOP) {
            if (result==HAL_OK) arm_box[addr].stops=0;
            else if (arm_box[addr].stops && !rx_restart_req && !rx_aborting && !tx_quarantined)
                --arm_box[addr].stops;
        } else if (arm_box[addr].active && !arm_box[addr].failed) {
            if (result == HAL_OK) {
                arm_box[addr].consec_fail = arm_box[addr].lock_retries = 0U;
                arm_box[addr].streaming = transfer.function == X42S_VELOCITY;
                arm_box[addr].ack_ms=now;
                if (!arm_box[addr].streaming) arm_box[addr].watch=0U;
                /* Two long FD acknowledgments can coincide at handoff. Move
                 * only the routine, still fresh observation into the next
                 * interval. Current, encoders and urgent reads never wait. */
                if (arch_scan.active && transfer.function==X42S_TRAJECTORY_POSITION &&
                    ++arch_scan.locks==2 && arch_scan.status && !arch_scan.urgent) {
                    uint8_t id=ARM_Z_MOTOR_ADDR+arch_scan.slot;
                    if (axis_cache[id].status_valid && now-axis_cache[id].status_ms<=70U) {
                        arch_scan.carry=arch_scan.status;
                        arch_scan.status=0;
                    }
                }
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
            uint8_t member = (uint8_t)(1U << (addr - ARM_Z_MOTOR_ADDR));
            int32_t slack = arch_scan.active ? (int32_t)(arch_scan.tick + 20U - now) :
                            (int32_t)(arm_box[addr].poll_at - now);
            if (result!=HAL_OK && arm_box[addr].active && !arm_box[addr].failed &&
                       (arm_box[addr].poll_ms || arch_scan.active) && !arm_box[addr].retried &&
                       !((pending_position_mask | pending_status_mask) & bit) &&
                       slack > 2) {
                /* One spare-slot retry. Preserve the other type's next slot
                 * even if one feedback channel is permanently absent. */
                arm_box[addr].retried = 1U;
                if (arch_scan.active) {
                    if (transfer.function == X42S_READ_POSITION) arch_scan.pos |= member;
                    else arch_scan.urgent |= member;
                } else if (transfer.function == X42S_READ_POSITION) pending_position_mask |= bit;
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
                !(motor_bus_chassis_moving() &&
                  (address == ARM_Z_MOTOR_ADDR || address == ARM_X_MOTOR_ADDR)) &&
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
    if (!frame || length<3U || length>sizeof(bus3_tx_dma) ||
        frame[length-1U]!=X42S_FRAME_END) return 0U;
    uint8_t function = frame[1];
    uint8_t address = function == X42S_SYNC ? MOTOR_BUS_X42S_SYNC_ACK_ADDR : frame[0];
    if (!address || address>MOTOR_BUS_CACHE_ADDR_MAX ||
        (function==X42S_STOP && length!=X42S_STOP_SIZE) ||
        (function==X42S_ENABLE && (length!=6U || (address==ARM_Z_MOTOR_ADDR && frame[3]!=1U))))
        return 0U;
    uint8_t stop_now = (function == X42S_STOP && frame[3] == X42S_EXECUTE_NOW) ||
                       function == X42S_ABORT_HOMING;
    if (phase != BUS_IDLE || tx_quarantined || !bus_gap_elapsed(now) ||
        (!stop_now && (rx_restart_req || transport_fault)) ||
        (!stop_now && motor_bus_is_quiet(&quiet[address], now))) return 0U;

    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint8_t live_arm = arm_addr(address) && (arm_box[address].active || arm_box[address].stops);
    /* Leave one final gap between the last arm FE and a new wheel group. */
    if (!arm_gap_elapsed()) {
        __set_PRIMASK(irq);
        return 0U;
    }
    /* Recheck with interrupts masked, including the generic query path.
     * Wheel preloads and sync always retain the original gap. */
    if ((guard != NULL && !guard()) ||
        (arm_addr(address) && is_motion_command(function) &&
         (arm_stop_pending(address-ARM_Z_MOTOR_ADDR) ||
          (address==ARM_Z_MOTOR_ADDR && !arm_tray_interlock_ok()) ||
          (frame==queued.data && queued.generation!=arm_generation[address-ARM_Z_MOTOR_ADDR]))) ||
        (safety_is_estop() && !stop_now && reply != REPLY_QUERY) ||
        (rx_restart_req && !stop_now) || (function==X42S_STOP && fe_wait(address,now))) {
        __set_PRIMASK(irq);
        return 0U;
    }
    started_cycles=DWT->CYCCNT;
    memcpy(bus3_tx_dma, frame, length);
    tx_done = tx_error = tx_abort_done = 0U;
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart3, bus3_tx_dma, length);
    if (status == HAL_OK) {
        if (chassis && guard && address==CHASSIS_MOTOR_ADDR_0 && function!=X42S_SYNC) {
            beat_cycles=started_cycles;
            beat_us=0;
            due_status=deferred_status;
            deferred_status=0;
        }
        if (function==X42S_STOP && stop_now) {
            fe_seen|=(uint8_t)(1U<<address);
            fe_ms[address]=now;
            fe_cycles[address]=started_cycles;
        }
        transfer.address = address;
        transfer.function = function;
        transfer.chassis = chassis;
        transfer.active_query = reply == REPLY_QUERY && live_arm && arm_box[address].active &&
            (function == X42S_READ_POSITION || function == X42S_READ_STATUS);
        transfer.reply = reply;
        transfer.deadline = now + MOTOR_BUS_TX_TIMEOUT_MS;
        phase = BUS_TX;
    }
    __set_PRIMASK(irq);
    if (status != HAL_OK) {
        /* The sole TX owner should never see BUSY with no transfer active. */
        tx_quarantined = transport_fault = 1U;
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
    if (!feedback_enabled || motor_bus_before(now,next_rpm_ms)) return 0U;
    /* One address per beat. Skip blocked addresses without spending a
     * second transaction. A missed deadline must not cause a burst. */
    for (unsigned k=0;k<CHASSIS_MOTOR_COUNT;k++) {
        uint8_t address=feedback_addresses[feedback_index];
        if (!addr_is_offline(address,now) && !address_motion_blocked(address) &&
            !motor_bus_is_quiet(&quiet[address],now)) {
            if (motor_bus_x42s_send_query(address,X42S_READ_RPM)!=HAL_OK) return 0U;
            next_rpm_ms=now+MOTOR_BUS_RPM_POLL_MS;
            feedback_index=(uint8_t)((feedback_index+1U)%CHASSIS_MOTOR_COUNT);
            return 1U;
        }
        feedback_index=(uint8_t)((feedback_index+1U)%CHASSIS_MOTOR_COUNT);
    }
    next_rpm_ms=now+MOTOR_BUS_RPM_POLL_MS;
    return 0U;
}

static uint8_t wheels_paused(void)
{
    return zb.active || (!motor_bus_chassis_moving() && !motor_bus_chassis_settling() &&
        (arch_scan.active || arm_box[ARM_Z_MOTOR_ADDR].active || arm_box[ARM_X_MOTOR_ADDR].active ||
         arm_box[ARM_R_MOTOR_ADDR].active));
}

static uint8_t take_pending_from(uint32_t *mask, uint8_t *rr_next, uint8_t func,
                                 uint8_t *address, uint8_t *func_out, uint32_t now_ms)
{
    const uint8_t count = MOTOR_BUS_CACHE_ADDR_MAX;
    for (uint8_t k = 0U; k < count; ++k) {
        uint8_t addr = (uint8_t)(1U + ((*rr_next - 1U + k) % count));
        if ((*mask & (1UL << addr)) == 0U) continue;
        if (arm_addr(addr) && (arm_box[addr].active || arch_scan.active)) continue;
        if (addr==ARM_Z_MOTOR_ADDR && zb.active) continue;
        if (addr<=4U && wheels_paused()) continue;
        if (motor_bus_is_quiet(&quiet[addr],now_ms)) continue;
        /* Defer a pending wheel status at most one beat. Do not clear
         * its request or delay X position, homing, RPM, or any stop. */
        if (addr<=4U && func==X42S_READ_STATUS && !(due_status&(1U<<addr)) && loaded_beat()) {
            deferred_status|=(uint8_t)(1U<<addr);
            continue;
        }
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
    item.generation = arm_addr(frame[0]) ? arm_generation[frame[0]-ARM_Z_MOTOR_ADDR] : 0;
    if (arm_addr(frame[0]) && is_motion_command(frame[1]) &&
        arm_stop_pending(frame[0]-ARM_Z_MOTOR_ADDR)) return HAL_BUSY;
    if (frame[0] == ARM_Z_MOTOR_ADDR) {
        if (zb.active) return z_submit(frame, length);
        if (z_stop_tries && is_motion_command(frame[1])) return HAL_BUSY;
    }
    if (arm_addr(frame[0]) && is_motion_command(frame[1])) {
        /* Only motor_bus_arm_lock may submit motion while FD owns the axis. */
        if (arm_box[frame[0]].active || arm_box[frame[0]].stops) return HAL_BUSY;
    }
    memcpy(item.data, frame, length);
    item.length = length;
    item.queued_ms = HAL_GetTick();
    if (osMessageQueuePut(tx_queue, &item, 0U, 0U) != osOK) {
        return HAL_BUSY;
    }
    motor_bus_x42s_wake_task();
    return HAL_OK;
}

static void service_tx(uint32_t now)
{
    if (tx_quarantined) {
        if (!uart_recover_tx(&huart3,&tx_recovery,now)) return;
        tx_error=tx_done=tx_abort_done=tx_quarantined=0;
        /* Keep transport_fault visible until RX is armed and the fault has reached the chassis. */
        next_control_ms=now+1U;
        rx_restart_req=1U;
        motor_bus_z_hold();
    }
    if (phase == BUS_TX_ABORT) {
        if (tx_abort_done || !motor_bus_before(now, transfer.deadline)) {
            if (!tx_abort_done) tx_quarantined = transport_fault = 1U;
            finish_transfer(HAL_ERROR, now);
        }
        return;
    }
    if (phase != BUS_TX) return;
    if (tx_error || (!tx_done && !motor_bus_before(now, transfer.deadline))) {
        transport_fault=1U;
        phase = BUS_TX_ABORT;
        transfer.deadline = now + MOTOR_BUS_TX_TIMEOUT_MS;
        if (HAL_UART_AbortTransmit_IT(&huart3) != HAL_OK) {
            tx_quarantined = transport_fault = 1U;
            finish_transfer(HAL_ERROR, now);
        }
        return;
    }
    if (!tx_done) return;

    last_tx_cycles = tx_done_cycles;
    have_tx_end = 1U;
    long_turnaround = transfer.chassis;
    uint8_t function = transfer.function;
    if (transfer.chassis) {
        /* Allow the original bus turnaround after every wheel command. */
        next_control_ms = tx_done_ms + MOTOR_BUS_X42S_SYNC_GAP_MS + 1U;
        if (function == X42S_SYNC) {
            if (motor_bus_before(next_query_ms,next_control_ms)) next_query_ms=next_control_ms;
            /* Anchor exactly one encoder read to each SYNC. Keep the
             * entire 4 ms quiet interval even after the expected ACK. */
            next_rpm_ms=next_control_ms;
        }
    }
    uint32_t window = transfer.reply == REPLY_REQUIRED ? MOTOR_BUS_CONTROL_ACK_MS :
        transfer.chassis ? MOTOR_BUS_X42S_SYNC_GAP_MS + 1U : MOTOR_BUS_REPLY_TIMEOUT_MS;
    if (function == X42S_SET_PID || function == X42S_SET_STIFFNESS) window = 60U;
    if (transfer.active_query && !motor_bus_chassis_moving()) window = ARM_QUERY_TIMEOUT_MS;
    transfer.deadline = tx_done_ms + window;
    reply_matched = 0U;
    phase = BUS_REPLY;
}

static void service_reply(uint32_t now)
{
    if (phase != BUS_REPLY) return;
    if (reply_matched) {
        if (transfer.chassis && transfer.function!=X42S_SYNC &&
            !motor_bus_chassis_initializing() && reply_result==HAL_OK) {
            long_turnaround=0U;
            next_control_ms=now;
        }
        if (reply_result == HAL_OK &&
            (transfer.function == X42S_STOP || is_motion_command(transfer.function))) {
            clear_address_motion_blocked(transfer.address);
            motion_fail_count[transfer.address] = 0U;
        }
        finish_transfer(reply_result, now);
    } else if (rx_restart_req || !motor_bus_before(now, transfer.deadline)) {
        rx_frame_used = 0U;
        if (transfer.reply == REPLY_OPTIONAL && !transport_fault) {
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
            rx_aborting = 0U;
            rx_retry_ms = now+MOTOR_BUS_RX_RETRY_MS;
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
        X42S_READ_STATUS, X42S_READ_POSITION, X42S_READ_PHASE_CURRENT, X42S_READ_RPM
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
    if (!z_stop_tries && motor_bus_is_quiet(&quiet[ARM_Z_MOTOR_ADDR], now)) {
        __set_PRIMASK(key);
        return 0U;
    }
    if (z_stop_tries) {
        if (fe_wait(ARM_Z_MOTOR_ADDR,now)) { __set_PRIMASK(key); return 0U; }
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
                if (zb.step == 0U) {
                    ++zb.group_seq;
                    zb.start_ms = now;
                    zb.next_ms = now + ARM_Z_SEEK_SAMPLE_MS;
                }
            }
        } else if (!z_stop_tries) {
            zb.fb.failed = 1U;
        }
    }
    __set_PRIMASK(key);
    return 1U;
}

/* The single DMA owner visits all emergency slots before ordinary feeds.
 * Each mailbox holds exactly one unacknowledged command. */
static uint8_t check_arm_leases(uint32_t now)
{
    uint8_t stops=0;
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    /* HOME sends one persistent F6, not a stream. Its authority is
     * renewed only by a coherent status + position + speed sample AND
     * a live ArmTask. Repeated reads of an old tuple never extend it. */
    if (zb.active && zb.watching && !zb.inhibited) {
        if (now-zb.last_good_ms>=75U) zb.fb.stale=1U;
        if (zb.fb.stale || zb.fb.phase_ma>=ARM_Z_CRASH_CURRENT_MA ||
            now-zb.feed_ms>=ARM_FEED_TIMEOUT_MS || transport_fault)
            z_inhibit();
    }
    for (uint8_t a=ARM_Z_MOTOR_ADDR;a<=ARM_R_MOTOR_ADDR;++a) {
        uint8_t expired=arm_box[a].watch &&
            (now-arm_box[a].feed_ms>=ARM_FEED_TIMEOUT_MS ||
             now-arm_box[a].ack_ms>=ARM_FEED_TIMEOUT_MS ||
             (a==ARM_Z_MOTOR_ADDR && (!axis_cache[a].position_valid ||
               now-axis_cache[a].position_ms>=ARM_FEED_TIMEOUT_MS)));
        if (a==ARM_Z_MOTOR_ADDR && arm_box[a].current &&
            (now-arm_box[a].supervisor_ms>=ARM_FEED_TIMEOUT_MS ||
             (axis_cache[a].current_valid && (axis_cache[a].current_ma>=ARM_Z_CRASH_CURRENT_MA ||
               now-axis_cache[a].current_ms>=ARM_FEED_TIMEOUT_MS)))) expired=1;
        if (arm_box[a].active && (expired || safety_is_estop() || transport_fault ||
            (a==ARM_R_MOTOR_ADDR && rotation_unsafe(now)) ||
            (a==ARM_Z_MOTOR_ADDR && !arm_tray_interlock_ok()) ||
            (arm_box[a].pending && now-arm_box[a].feed_ms>=ARM_FEED_TIMEOUT_MS))) r_inhibit(a);
        stops|=arm_box[a].stops;
    }
    __set_PRIMASK(key);
    return stops;
}

static uint8_t service_arm_bus(void)
{
    static unsigned cursor;
    for (unsigned pass=0;pass<2;++pass) for (unsigned k=0;k<3;++k) {
        const unsigned i=pass ? (cursor+k)%3U : k;
        const uint8_t addr=ARM_Z_MOTOR_ADDR+(uint8_t)i;
        uint8_t stop[X42S_STOP_SIZE];
        uint32_t key=__get_PRIMASK();
        __disable_irq();
        uint8_t work=arm_box[addr].stops || (pass && arm_box[addr].pending &&
            !motor_bus_is_quiet(&quiet[addr],HAL_GetTick()));
        if (arm_box[addr].stops && fe_wait(addr,HAL_GetTick())) work=0;
        if (work) {
            const uint8_t *frame=arm_box[addr].frame;
            uint8_t len=arm_box[addr].len;
            if (arm_box[addr].stops) {
                motor_bus_stop_frame(stop,addr,X42S_EXECUTE_NOW);
                frame=stop;
                len=X42S_STOP_SIZE;
            }
            if (start_transfer(frame,len,REPLY_REQUIRED,0U,NULL)) {
                cursor=(i+1U)%3U;
                if (phase==BUS_TX) arm_box[addr].flight=1U;
                else if (!arm_box[addr].stops) r_inhibit(addr);
            }
        }
        __set_PRIMASK(key);
        if (work) return 1U;
    }
    return 0U;
}

static uint8_t service_arm_feedback(uint32_t now)
{
    static unsigned cursor;
    for (unsigned pass=0;pass<3;++pass) for (unsigned k=0;k<3;++k) {
        unsigned i=(cursor+k)%3U;
        uint8_t addr=ARM_Z_MOTOR_ADDR+(uint8_t)i;
        uint32_t bit=1UL<<addr;
        uint8_t scan=arch_scan.active;
        uint8_t fast=addr==ARM_Z_MOTOR_ADDR && arm_box[addr].active && arm_box[addr].poll_ms==4U;
        uint8_t member=(uint8_t)(1U<<i);
        uint8_t witness=!arm_box[addr].active && !zb.active &&
            (scan || (addr==ARM_Z_MOTOR_ADDR && arm_box[ARM_R_MOTOR_ADDR].active));
        if (scan && arm_box[addr].active && arm_box[addr].wait_ack && pass) continue;
        if (!witness && (!arm_box[addr].active || arm_box[addr].failed)) continue;
        if (motor_bus_is_quiet(&quiet[addr],now)) continue;
        /* Wait for both staggered command phases (0 / 10 ms) before
         * spending the flexible status slot. Never defer a recheck. */
        if (scan && !fast && pass==2 && !(arch_scan.urgent & member) && now-arch_scan.tick<12 &&
            arm_box[5].watch && arm_box[6].watch && arm_box[7].watch &&
            axis_cache[addr].status_valid && now-axis_cache[addr].status_ms<70) continue;
        uint8_t fn;
        if (pass==0 && arm_box[addr].current && !motor_bus_before(now,arm_box[addr].current_at))
            fn=X42S_READ_PHASE_CURRENT;
        else if (pass==1 && (scan && !fast ? (arch_scan.pos & member) : (pending_position_mask & bit)))
            fn=X42S_READ_POSITION;
        else if (pass==2 && (scan && !fast ? ((arch_scan.status|arch_scan.urgent) & member) :
                 (!witness && (pending_status_mask & bit)))) fn=X42S_READ_STATUS;
        else continue;
        uint32_t key=__get_PRIMASK();
        __disable_irq();
        uint8_t sent=0U;
        /* Only a still-fresh routine status may wait for the other half
         * of a 20 ms arm sample. Never defer a lock, current or encoder. */
        if (fn==X42S_READ_STATUS && !fast && !arm_box[addr].wait_ack &&
            !(arch_scan.urgent&member) && !(due_status&bit) && axis_cache[addr].status_valid &&
            (axis_cache[addr].status_flags&9U)==1U && now-axis_cache[addr].status_ms<70U &&
            loaded_beat()) {
            deferred_status|=(uint8_t)bit;
            if (scan) arch_scan.carry|=member;
            __set_PRIMASK(key);
            continue;
        }
        if ((witness || (arm_box[addr].active && !arm_box[addr].failed)) &&
            motor_bus_x42s_send_query(addr,fn)==HAL_OK) {
            if (fn==X42S_READ_PHASE_CURRENT) arm_box[addr].current_at=now+20U;
            if (fn==X42S_READ_POSITION) pending_position_mask&=~bit;
            if (fn==X42S_READ_STATUS) pending_status_mask&=~bit;
            if (scan && fn==X42S_READ_POSITION) arch_scan.pos&=(uint8_t)~member;
            if (scan && fn==X42S_READ_STATUS) {
                arch_scan.status&=(uint8_t)~member;
                arch_scan.urgent&=(uint8_t)~member;
                arch_scan.carry&=(uint8_t)~member;
            }
            cursor=(i+1U)%3U;
            sent=1U;
        }
        __set_PRIMASK(key);
        return sent;
    }
    return 0U;
}

static uint8_t service_control_queue(uint32_t now)
{
    if (!have_queued && osMessageQueueGet(tx_queue, &queued, NULL, 0U) == osOK)
        have_queued = 1U;
    if (!have_queued) return 0U;
    uint8_t function = queued.data[1];
    uint8_t id=queued.data[0];
    if ((id==ARM_Z_MOTOR_ADDR && zb.active) ||
        (arm_addr(id) && (id==ARM_Z_MOTOR_ADDR || is_motion_command(function)) &&
         queued.generation!=arm_generation[id-ARM_Z_MOTOR_ADDR])) {
        have_queued = 0U; /* displaced by HOME or by an abort */
    } else if (arm_addr(queued.data[0]) && is_motion_command(function) &&
               (arm_box[queued.data[0]].active || arm_box[queued.data[0]].stops)) {
        have_queued = 0U; /* no stale R jog may follow a stream or its stop */
    } else if (is_motion_command(function) &&
        (uint32_t)(now - queued.queued_ms) > MOTOR_BUS_MOTION_MAX_AGE_MS) {
        have_queued = 0U;
    } else if (function != X42S_STOP && function != X42S_ABORT_HOMING &&
               (safety_is_estop() || transport_fault ||
                (is_motion_command(function) && address_motion_blocked(queued.data[0])))) {
        have_queued = 0U;
    } else {
        uint8_t addr=queued.data[0];
        if (function!=X42S_STOP && function!=X42S_ABORT_HOMING &&
            motor_bus_is_quiet(&quiet[addr],now)) return 0U;
        reply_kind_t kind=(arm_addr(addr) && (function==0x0EU || function==X42S_ENABLE ||
            function==X42S_SET_MODE || function==X42S_SET_PID || function==X42S_SET_STIFFNESS ||
            function==X42S_START_HOMING || function==X42S_SET_HOMING_PARAMS || function==0x0AU))
            ? REPLY_REQUIRED:REPLY_OPTIONAL;
        if (!start_transfer(queued.data,queued.length,kind,0U,NULL)) return 0U;
        have_queued=0;
        return 1U;
    }
    return 0U;
}

static uint8_t service_travel_arm_poll(uint32_t now)
{
    if (safety_is_estop() || !motor_bus_chassis_moving() || motor_bus_chassis_group_active() ||
        rx_restart_req || transport_fault || !bus_gap_elapsed(now))
        return 0U;
    static const uint8_t addrs[2] = {ARM_Z_MOTOR_ADDR, ARM_X_MOTOR_ADDR};
    static uint8_t cursor = 0U;
    for (uint8_t k = 0U; k < 2U; ++k) {
        uint8_t idx = (uint8_t)((cursor + k) & 1U);
        uint8_t addr = addrs[idx];
        if (arm_box[addr].active || (addr == ARM_Z_MOTOR_ADDR && zb.active))
            continue;
        if (motor_bus_is_quiet(&quiet[addr], now))
            continue;
        uint32_t age = axis_cache[addr].position_valid ?
            (uint32_t)(now - axis_cache[addr].position_ms) : 1000U;
        if (age < 80U)
            continue;
        addr_offline_until_ms[addr] = 0U;
        if (motor_bus_x42s_send_query(addr, X42S_READ_POSITION) == HAL_OK) {
            uint32_t key = __get_PRIMASK();
            __disable_irq();
            pending_position_mask &= ~(1UL << addr);
            __set_PRIMASK(key);
            cursor = (uint8_t)(idx ^ 1U);
            return 1U;
        }
    }
    return 0U;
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
        motor_bus_z_hold();
    } else if (transport_fault && transport_fault_reported && !tx_quarantined &&
               !rx_restart_req && rx_dma_armed && phase==BUS_IDLE) {
        transport_fault=transport_fault_reported=0;
    }
    now=HAL_GetTick();
    uint8_t stops=check_arm_leases(now);
    schedule_arm_feedback(now);
    if (phase!=BUS_IDLE || tx_quarantined) return;
    /* Safety mailboxes outrank queued actions and asynchronous feedback. */
    if (z_stop_tries && service_z_bus()) return;
    if (stops && service_arm_bus()) return;
    if (zb.active && service_z_bus()) return;
    if (service_travel_arm_poll(now)) return;
    if (motor_bus_chassis_service(now)) return;
    if (motor_bus_chassis_moving() && !rx_restart_req && !transport_fault &&
        bus_gap_elapsed(now) && query_wheel_rpm(now)) return;
    if (service_arm_bus()) return;
    if (!bus_gap_elapsed(now)) return;
    if (service_control_queue(now)) return;
    if (rx_restart_req || transport_fault) return;
    if (service_arm_feedback(now)) return;
    /* A collision home can finish inside 60 ms. Use the requested 3B
     * slot now, independent of the background telemetry cadence. */
    const uint32_t xbit=1UL<<ARM_X_MOTOR_ADDR;
    if ((pending_homing_mask & xbit) && !arm_box[ARM_X_MOTOR_ADDR].active &&
        !motor_bus_is_quiet(quiet+ARM_X_MOTOR_ADDR,now) &&
        motor_bus_x42s_send_query(ARM_X_MOTOR_ADDR,X42S_READ_HOMING_STATUS)==HAL_OK) {
        pending_homing_mask&=~xbit;
        return;
    }
    uint8_t paused=wheels_paused();
    /* A high return can overlap the next leg. Refresh measured RPM
     * after the time-critical arm reads, even before the first SYNC. */
    if (paused && (zb.active || safety_is_estop() || !arm_refresh_wheels())) next_rpm_ms=now;
    else if (query_wheel_rpm(now)) return;
    if (motor_bus_before(now,next_query_ms)) return;
    uint8_t address, function;
    if (take_pending_query(&address,&function,now))
        (void)motor_bus_x42s_send_query(address,function);
    next_query_ms=now+(motor_bus_chassis_stopped() ? MOTOR_BUS_QUERY_PERIOD_MS : MOTOR_BUS_DRIVE_QUERY_MS);
}

void motor_bus_x42s_wake_task(void)
{
    if (tx_task_id != NULL) (void)osThreadFlagsSet(tx_task_id, MOTOR_BUS_WAKE_FLAG);
}

HAL_StatusTypeDef motor_bus_x42s_transport_init(void)
{
    motor_bus_x42s_dwt_init();
#if defined(TIM7)
    gap_timer_init();
#endif
    feedback_index=rotate_floor.valid=rx_glitch_streak=0U;
    have_bus_end = 0U;
    memset((void*)init_ack,0,sizeof(init_ack));
    window_ms=HAL_GetTick(); window_us=occupancy_peak=0;
    beat_us=beat_cycles=deferred_status=due_status=0;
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
    if (!transfer.chassis) mark_bus_end();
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
    /* A restarted receiver cannot certify an in-flight motion. Revoke
     * the lease even if the RX abort finishes within one worker tick. */
    transport_fault = 1U;
    rx_restart_req = 1U;
    motor_bus_x42s_wake_task();
}

void motor_bus_x42s_uart_rx_glitch(void)
{
    /* Transient FE/NE/ORE glitches on the shared half-duplex motor bus
     * restart RX DMA cleanly without dropping a parked chassis or killing
     * Z homing; escalate to transport_fault on a persistent burst. */
    rx_restart_req = 1U;
    if (++rx_glitch_streak >= 12U) {
        rx_glitch_streak = 0U;
        transport_fault = 1U;
    }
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
    motor_bus_x42s_wake_task();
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
    motor_bus_x42s_wake_task();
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
    motor_bus_x42s_wake_task();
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

HAL_StatusTypeDef motor_bus_x42s_clear_position(uint8_t address)
{
    const uint8_t frame[] = {address, 0x0AU, 0x6DU, 0x6BU};
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX)
        return HAL_ERROR;
    return send_frame_async(frame, (uint16_t)sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_clear_protection(uint8_t address)
{
    const uint8_t frame[] = {address, 0x0EU, 0x52U, 0x6BU};
    if (address == 0U)
        return HAL_ERROR;
    return send_frame_async(frame, (uint16_t)sizeof(frame));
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

HAL_StatusTypeDef motor_bus_x42s_set_mode(uint8_t address, uint8_t ctrl_mode, uint8_t save)
{
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX || ctrl_mode > 1U || save > 1U)
        return HAL_ERROR;
    const uint8_t frame[] = {address, X42S_SET_MODE, 0x69U, save, ctrl_mode, X42S_FRAME_END};
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_set_pid(uint8_t address, uint8_t save,
                                         uint32_t ptkp, uint32_t pbkp,
                                         uint32_t vkp, uint32_t vki)
{
    uint8_t frame[X42S_PID_SIZE];
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX || save > 1U)
        return HAL_ERROR;
    motor_bus_pid_frame(frame, address, save, ptkp, pbkp, vkp, vki);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_set_stiffness(uint8_t address, uint8_t save,
                                               uint32_t stiffness)
{
    uint8_t frame[X42S_STIFFNESS_SIZE];
    if (address == 0U || address > MOTOR_BUS_CACHE_ADDR_MAX || save > 1U)
        return HAL_ERROR;
    motor_bus_stiffness_frame(frame, address, save, stiffness);
    return send_frame_async(frame, sizeof(frame));
}

HAL_StatusTypeDef motor_bus_x42s_enable(uint8_t address, uint8_t enable, uint8_t synchronized)
{
    if (address==ARM_Z_MOTOR_ADDR && enable!=1U) {
        motor_bus_z_hold();
        return HAL_ERROR;
    }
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

HAL_StatusTypeDef motor_bus_x42s_set_velocity_clim(uint8_t address, int16_t rpm, uint16_t acceleration,
                                                 uint16_t max_ma, uint8_t synchronized)
{
    uint8_t frame[X42S_VELOCITY_CLIM_SIZE];
    uint32_t rpm_x10 = (uint32_t)(rpm < 0 ? -(int32_t)rpm : rpm) * 10U;
    if (rpm == 0) return motor_bus_x42s_stop(address, synchronized);
    if (rpm_x10 > MOTOR_BUS_X42S_MAX_RPM * 10U) rpm_x10 = MOTOR_BUS_X42S_MAX_RPM * 10U;
    if (max_ma > 5000U) max_ma = 5000U;
    motor_bus_velocity_clim_frame(frame, address, rpm < 0, (uint16_t)rpm_x10,
                                  acceleration, max_ma, synchronized);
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

HAL_StatusTypeDef motor_bus_arm_feed(uint8_t addr, int16_t rpm_x10, uint16_t ramp)
{
    uint8_t frame[X42S_VELOCITY_SIZE];
    uint16_t mag=(uint16_t)(rpm_x10<0 ? -(int32_t)rpm_x10 : rpm_x10);
    if (!arm_addr(addr) || !ramp || mag>MOTOR_BUS_X42S_MAX_RPM*10U ||
        address_motion_blocked(addr)) return HAL_ERROR;
    motor_bus_velocity_frame(frame,addr,rpm_x10<0,mag,ramp,X42S_EXECUTE_NOW);
    return r_submit(frame,sizeof(frame));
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

void motor_bus_x42s_get_stats(motor_bus_x42s_stats_t *stats)
{
    if (stats == NULL)
        return;
    stats->tx_failed = tx_failed;
    stats->optional_ack_misses = optional_ack_misses;
    stats->faulted = transport_fault;
    stats->motion_blocked = motion_blocked_mask != 0U ? 1U : 0U;
}
