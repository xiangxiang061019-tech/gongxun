/* Exercise the DMA byte ring and transfer ownership in the actual UART drivers. */
#include <assert.h>
#include <stdio.h>

#ifdef TEST_SERVO_DMA
#include "../APP/servo/servo_bus.c"
#define TEST_UART huart6
#define RX_EVENT() servo_rx_chunk(0U)
#else
#include "../APP/motor_bus/motor_bus_x42s.c"
#include "../APP/motor_bus/motor_bus_chassis.c"
#define TEST_UART huart3
#define RX_EVENT() motor_bus_x42s_rx_event()
#endif

static DMA_HandleTypeDef dma;
static test_uart_regs_t uart_regs;
UART_HandleTypeDef TEST_UART = {.Instance = &uart_regs, .hdmarx = &dma, .Init.BaudRate = 1000000U};
struct test_core_debug test_core_debug;
struct test_dwt test_dwt;
uint32_t SystemCoreClock = 180000000U;
static uint8_t *rx_data;
static uint16_t rx_size, rx_pos;
static uint32_t now, mask;
static const uint8_t *sent_bytes;
static uint8_t tx_starts, reject_abort;
static struct {
    uint32_t count, head, tail, item_size, depth;
    uint8_t items[32U][64U];
} test_tx_queue;

osMessageQueueId_t osMessageQueueNew(uint32_t count, uint32_t size, const void *attr)
{
    (void)attr;
    assert(count <= 32U && size <= sizeof(test_tx_queue.items[0]));
    memset(&test_tx_queue, 0, sizeof(test_tx_queue));
    test_tx_queue.depth = count;
    test_tx_queue.item_size = size;
    return &test_tx_queue;
}

uint32_t osMessageQueueGetSpace(osMessageQueueId_t id)
{
    (void)id;
    return test_tx_queue.depth - test_tx_queue.count;
}

uint32_t osMessageQueueGetCount(osMessageQueueId_t id)
{
    (void)id;
    return test_tx_queue.count;
}

int osMessageQueueReset(osMessageQueueId_t id)
{
    (void)id;
    test_tx_queue.count = test_tx_queue.head = test_tx_queue.tail = 0U;
    return osOK;
}

int osMessageQueueGet(osMessageQueueId_t id, void *item, uint8_t *priority, uint32_t timeout)
{
    (void)id;
    (void)priority;
    assert(timeout == 0U);
    if (test_tx_queue.count == 0U) return osError;
    memcpy(item, test_tx_queue.items[test_tx_queue.head], test_tx_queue.item_size);
    test_tx_queue.head = (test_tx_queue.head + 1U) % test_tx_queue.depth;
    --test_tx_queue.count;
    return osOK;
}

int osMessageQueuePut(osMessageQueueId_t id, const void *item, uint8_t priority, uint32_t timeout)
{
    (void)id;
    (void)priority;
    assert(timeout == 0U);
    if (test_tx_queue.count == test_tx_queue.depth) return osError;
    memcpy(test_tx_queue.items[
               (test_tx_queue.head + test_tx_queue.count) % test_tx_queue.depth],
           item, test_tx_queue.item_size);
    ++test_tx_queue.count;
    return osOK;
}

#ifndef TEST_SERVO_DMA
static uint8_t estop;
static void rx_write(const uint8_t *data, uint16_t len);
uint8_t safety_is_estop(void) { return estop; }
void safety_beat(uint8_t id) { (void)id; }

HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *uart)
{
    assert(uart == &huart3);
    if (reject_abort) return HAL_ERROR;
    motor_bus_x42s_uart_tx_aborted();
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *uart)
{
    assert(uart == &huart3);
    motor_bus_x42s_uart_rx_aborted();
    return HAL_OK;
}
#endif

uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1U; }
void __enable_irq(void) { mask = 0U; }
void __set_PRIMASK(uint32_t key) { mask = key; }
#ifdef TEST_SERVO_DMA
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *uart)
{
    assert(uart == &huart6);
    servo_rx_aborted();
    return HAL_OK;
}
#endif
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t len)
{
    rx_data = buffer;
    rx_size = len;
    rx_pos = 0U;
    uart->hdmarx->remaining = len;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *buffer, uint16_t len)
{
    (void)uart;
    assert(len >= 3U);
    sent_bytes = buffer;
    ++tx_starts;
    return HAL_OK;
}

#ifdef TEST_SERVO_DMA
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *uart)
{
    assert(uart == &huart6);
    if (reject_abort) return HAL_ERROR;
    servo_tx_aborted();
    return HAL_OK;
}
#endif

static void rx_write(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0U; i < len; ++i) {
        rx_data[rx_pos] = data[i];
        rx_pos = (uint16_t)((rx_pos + 1U) % rx_size);
        dma.remaining = rx_size - rx_pos;
        if (rx_pos == 0U || rx_pos == rx_size / 2U) RX_EVENT();
    }
    RX_EVENT();
}

#ifndef TEST_SERVO_DMA
static void complete_dma(uint8_t ack)
{
    assert(phase == BUS_TX);
    uint8_t address = sent_bytes[0] == 0U ? MOTOR_BUS_X42S_SYNC_ACK_ADDR : sent_bytes[0];
    uint8_t function = sent_bytes[1];
    motor_bus_x42s_uart_tx_complete();
    if (ack) {
        const uint8_t frame[] = {address, function, ack, X42S_FRAME_END};
        rx_write(frame, sizeof(frame));
    }
    service_bus();
}

static void bus_tick(uint32_t elapsed)
{
    now += elapsed;
    test_dwt.CYCCNT += elapsed * (SystemCoreClock / 1000U);
    service_bus();
}

static void test_chassis_exchange(void)
{
    now = 1000U;
    next_control_ms = now;
    next_query_ms = now + 1000U;
    feedback_enabled = 0U;
    tx_task_id = osThreadGetId();
    motor_bus_chassis_init();
    service_bus();
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT * 3U; ++i) {
        assert(phase == BUS_TX && !motor_bus_chassis_ready());
        complete_dma(2U);
        bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    }
    assert(motor_bus_chassis_ready() && motor_bus_chassis_stopped());

    const int16_t speed[] = {250, -360, 440, 600};
    int16_t sent[CHASSIS_MOTOR_COUNT];
    motor_bus_chassis_set_velocity(speed);
    bus_tick(CHASSIS_WHEEL_UPDATE_MS);
    uint8_t starts = tx_starts;
    assert(phase == BUS_TX && sent_bytes[1] == X42S_VELOCITY);
    service_bus();
    assert(tx_starts == starts); /* Keep the DMA-owned frame intact. */
    complete_dma(0U);
    bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    assert(optional_ack_misses == 1U && tx_starts == starts + 1U);
    complete_dma(2U);
    bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    assert(sent_bytes[1] == X42S_VELOCITY);

    /* Stop arrives while a wheel preload is in flight. No sync may follow. */
    motor_bus_chassis_sent(sent);
    assert(all_zero(sent));
    estop = 1U;
    complete_dma(2U);
    for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i) {
        bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
        assert(phase == BUS_TX && sent_bytes[1] == X42S_STOP);
        assert(sent_bytes[3] == X42S_EXECUTE_NOW);
        if (i == CHASSIS_MOTOR_COUNT - 1U) assert(!motor_bus_chassis_stopped());
        complete_dma(2U);
    }
    assert(motor_bus_chassis_stopped());
    estop = 0U;
    bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    motor_bus_chassis_set_velocity(speed);
    bus_tick(CHASSIS_WHEEL_UPDATE_MS);
    for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i) {
        assert(sent_bytes[1] == X42S_VELOCITY);
        complete_dma(2U);
        bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    }
    assert(sent_bytes[1] == X42S_SYNC && phase == BUS_TX);
    motor_bus_chassis_sent(sent);
    assert(all_zero(sent));
    uint32_t sync_finished_at = now;
    next_query_ms = now;
    complete_dma(0U);
    assert(next_query_ms == sync_finished_at + MOTOR_BUS_X42S_SYNC_QUERY_GAP_MS + 1U);
    bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    assert(phase == BUS_IDLE && optional_ack_misses == 2U);
    motor_bus_chassis_sent(sent);
    assert(memcmp(sent, speed, sizeof(sent)) == 0);
    puts("PASS USART3 DMA completion, optional ACKs, four-wheel sync and emergency stop preemption");
}

static void test_arm_homing_exchange(void)
{
    uint8_t params_frame[X42S_HOMING_PARAMS_SIZE];
    uint8_t start_frame[X42S_START_HOMING_SIZE];
    uint8_t abort_frame[X42S_ABORT_HOMING_SIZE];
    uint8_t hf = 0U;
    uint32_t age = 0U;

    motor_bus_homing_params_frame(params_frame, 5U, 0U, 2U, 1U, 30U, 15000U,
                                  300U, 600U, 60U, 0U);
    assert(params_frame[0] == 5U && params_frame[1] == X42S_SET_HOMING_PARAMS &&
           params_frame[2] == 0xAEU && params_frame[3] == 0U &&
           params_frame[4] == 2U && params_frame[5] == 1U &&
           params_frame[6] == 0U && params_frame[7] == 30U &&
           params_frame[10] == 0x3AU && params_frame[11] == 0x98U &&
           params_frame[12] == 0x01U && params_frame[13] == 0x2CU &&
           params_frame[14] == 0x02U && params_frame[15] == 0x58U &&
           params_frame[16] == 0U && params_frame[17] == 60U &&
           params_frame[18] == 0U && params_frame[19] == X42S_FRAME_END);
    motor_bus_start_homing_frame(start_frame, 5U, 2U, 0U);
    assert(start_frame[0] == 5U && start_frame[1] == X42S_START_HOMING &&
           start_frame[2] == 2U && start_frame[3] == 0U &&
           start_frame[4] == X42S_FRAME_END);
    motor_bus_abort_homing_frame(abort_frame, 5U);
    assert(abort_frame[0] == 5U && abort_frame[1] == X42S_ABORT_HOMING &&
           abort_frame[2] == 0x48U && abort_frame[3] == X42S_FRAME_END);
    assert(motor_bus_reply_length(X42S_SET_HOMING_PARAMS) == 4U);
    assert(motor_bus_reply_length(X42S_START_HOMING) == 4U);
    assert(motor_bus_reply_length(X42S_ABORT_HOMING) == 4U);
    assert(motor_bus_reply_length(X42S_READ_HOMING_STATUS) == 4U);

    estop = 0U;
    motor_bus_chassis_stop();
    for (unsigned i = 0; i < CHASSIS_MOTOR_COUNT; ++i) {
        bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
        if (phase == BUS_TX) complete_dma(2U);
    }
    assert(motor_bus_chassis_stopped());
    pending_position_mask = 0U;
    pending_status_mask = 0U;
    pending_homing_mask = 0U;
    bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    assert(phase == BUS_IDLE);

    assert(motor_bus_x42s_set_homing_params(5U, 0U, 2U, 1U, 30U, 15000U,
                                           300U, 600U, 60U, 0U) == HAL_OK);
    bus_tick(1U);
    assert(phase == BUS_TX && sent_bytes[0] == 5U &&
           sent_bytes[1] == X42S_SET_HOMING_PARAMS && sent_bytes[2] == 0xAEU);
    complete_dma(2U);
    bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);
    assert(phase == BUS_IDLE);

    assert(motor_bus_x42s_start_homing(5U, 2U, 0U) == HAL_OK);
    bus_tick(1U);
    assert(phase == BUS_TX && sent_bytes[0] == 5U &&
           sent_bytes[1] == X42S_START_HOMING && sent_bytes[2] == 2U);
    complete_dma(2U);
    bus_tick(MOTOR_BUS_X42S_SYNC_GAP_MS + 1U);

    pending_position_mask = 0U;
    pending_status_mask = 0U;
    next_rpm_ms = now + 5000U;
    motor_bus_x42s_invalidate_homing_status(5U);
    assert(motor_bus_x42s_get_homing_status(5U, &hf, &age) == 0U);
    bus_tick(MOTOR_BUS_X42S_SYNC_QUERY_GAP_MS + 10U);
    assert(phase == BUS_TX && sent_bytes[0] == 5U &&
           sent_bytes[1] == X42S_READ_HOMING_STATUS);
    motor_bus_x42s_uart_tx_complete();
    {
        const uint8_t reply[] = {5U, X42S_READ_HOMING_STATUS, 0x07U, X42S_FRAME_END};
        rx_write(reply, sizeof(reply));
    }
    service_bus();
    assert(phase == BUS_IDLE);
    assert(motor_bus_x42s_get_homing_status(5U, &hf, &age) == 1U && hf == 0x07U);

    estop = 1U;
    assert(motor_bus_x42s_start_homing(5U, 2U, 0U) == HAL_OK);
    uint8_t before_estop_starts = tx_starts;
    bus_tick(1U);
    assert(tx_starts == before_estop_starts);
    assert(motor_bus_x42s_abort_homing(5U) == HAL_OK);
    bus_tick(1U);
    assert(tx_starts == before_estop_starts + 1U &&
           sent_bytes[1] == X42S_ABORT_HOMING && sent_bytes[2] == 0x48U);
    complete_dma(2U);
    estop = 0U;
    puts("PASS X42S collision homing params, trigger, 0x3B status poll and estop abort");
}
#endif

#ifdef TEST_SERVO_DMA
static void test_servo_calibration(void)
{
    servo_calibration_status_t cal;
    uint8_t ack[6] = {0xFF, 0xFF, SERVO_ID, 2U, 0U, 0U};

    servo_init();
    now = 1000U;
    mask = 0U;
    tx_starts = 0U;
    reject_abort = 0U;
    tx_quarantined = tx_active = tx_done = 0U;
    active_req = SERVO_REQ_NONE;
    next_poll = SERVO_REQ_NONE;
    last_poll_ms = next_attempt_ms = request_ms = 0U;

    servo_set_torque(0U);
    servo_poll();
    assert(tx_starts == 1U);
    assert(sent_bytes[4] == SERVO_CMD_WRITE);
    assert(sent_bytes[5] == SERVO_REG_TORQUE_EN);
    assert(sent_bytes[6] == 0U);
    ack[5] = frame_checksum(ack, 5U);
    rx_write(ack, sizeof(ack));
    servo_tx_complete();
    ++now;
    servo_poll();
    assert(servo_get_torque_enabled() == 0U);
    servo_calibration_get_status(&cal);
    assert(cal.last_result == SERVO_CAL_RESULT_TORQUE);

    servo_calibration_enter();
    telemetry.valid = 1U;
    telemetry.moving = 0U;
    telemetry_ms = position_ms = now;
    position_valid = 1U;

    position_raw = 700U;
    assert(servo_calibration_capture(SERVO_CAL_POINT_CLOSED) == 0U);
    position_raw = 900U;
    assert(servo_calibration_capture(SERVO_CAL_POINT_CENTER) == 0U);
    position_raw = 1100U;
    assert(servo_calibration_capture(SERVO_CAL_POINT_OPEN) == 1U);
    servo_calibration_get_status(&cal);
    assert(cal.active && cal.valid);
    assert(cal.captured_mask == SERVO_CAL_POINT_MASK);
    assert((cal.closed_raw == 700U) && (cal.center_raw == 900U));
    assert(cal.open_raw == 1100U && cal.point_order == 1U);

    assert(servo_calibration_apply(SERVO_CAL_POINT_CENTER, 321U));
    assert(move_pending && pending_pos == 900U && pending_speed == 321U);

    assert(servo_calibration_set_points(
        SERVO_CAL_POINT_MASK, 1100U, 900U, 700U));
    servo_calibration_get_status(&cal);
    assert(cal.valid && cal.point_order == 2U);

    servo_calibration_clear();
    assert(!servo_calibration_set_points(
        SERVO_CAL_POINT_MASK, 700U, 1200U, 1100U));
    servo_calibration_get_status(&cal);
    assert(!cal.valid && cal.last_error == SERVO_CAL_ERROR_ORDER);

    servo_calibration_clear();
    servo_calibration_enter();
    position_raw = 800U;
    position_ms = now - SERVO_CAL_POSITION_MAX_AGE_MS - 1U;
    assert(!servo_calibration_capture(SERVO_CAL_POINT_CLOSED));
    servo_calibration_get_status(&cal);
    assert(cal.last_error == SERVO_CAL_ERROR_STALE);
    assert(!servo_calibration_set_points(
        0x80U, 700U, 900U, 1100U));
    servo_calibration_get_status(&cal);
    assert(cal.last_error == SERVO_CAL_ERROR_RANGE);

    /* Reject wrapped negative encoder reading (>4095) and support hardware 0x80 midpoint reset */
    position_raw = 33040U;
    position_ms = now;
    assert(!servo_calibration_capture(SERVO_CAL_POINT_OPEN));
    servo_calibration_get_status(&cal);
    assert(cal.last_error == SERVO_CAL_ERROR_RANGE);

    now += 100U;
    tx_starts = 0U;
    servo_calibrate_midpoint();
    servo_poll();
    assert(tx_starts == 1U);
    assert(sent_bytes[4] == SERVO_CMD_WRITE);
    assert(sent_bytes[5] == SERVO_REG_TORQUE_EN);
    assert(sent_bytes[6] == SERVO_TORQUE_MIDPOINT);
    ack[5] = frame_checksum(ack, 5U);
    rx_write(ack, sizeof(ack));
    servo_tx_complete();
    ++now;
    servo_poll();
    servo_calibration_get_status(&cal);
    assert(cal.last_result == SERVO_CAL_RESULT_TORQUE);
    assert(!position_valid && cal.captured_mask == 0U && !cal.valid);

    /* Auxiliary bus servo (onboard tray turntable ID=2) shares USART6 without disturbing gripper cal */
    move_pending = 0U;
    now += 30U;
    tx_starts = 0U;
    assert(servo_set_aux_position(2U, 2048U, 500U, 0U));
    servo_poll();
    assert(tx_starts == 1U && sent_bytes[2] == 2U && sent_bytes[4] == SERVO_CMD_WRITE);
    assert(sent_bytes[5] == SERVO_REG_GOAL_POS && sent_bytes[6] == 0U && sent_bytes[7] == 8U);
    uint8_t aux_ack[6] = {0xFFU, 0xFFU, 2U, 2U, 0U, 0U};
    aux_ack[5] = frame_checksum(aux_ack, 5U);
    rx_write(aux_ack, sizeof(aux_ack));
    servo_tx_complete();
    ++now;
    servo_poll();
    assert(active_req == SERVO_REQ_NONE);
    puts("PASS servo torque mailbox, three-point gripper calibration, and aux tray servo");
}
#endif

int main(void)
{
#ifdef TEST_SERVO_DMA
    servo_init();
    now = 20U;
    servo_poll();
    assert(tx_starts == 1U && sent_bytes[4] == SERVO_CMD_PING);
    assert(servo_set_position(1234U, 50U, 0U));
    const uint8_t wrong_id[] = {0xFF,0xFF,2,2,0,0xFB};
    const uint8_t ack[] = {0xFF,0xFF,SERVO_ID,2,0,0xFC};
    rx_write(wrong_id, sizeof(wrong_id));
    servo_poll();
    assert(tx_starts == 1U && sent_bytes[4] == SERVO_CMD_PING);
    servo_tx_complete();
    now++;
    servo_poll();
    assert(active_req == SERVO_REQ_PING && move_pending);
    rx_write(ack, 2U);
    rx_write(ack + 2U, sizeof(ack) - 2U);
    servo_poll();
    assert(have_reply && move_pending && active_req == SERVO_REQ_NONE);
    now = 40U;
    servo_poll();
    assert(tx_starts == 2U && sent_bytes[4] == SERVO_CMD_WRITE && sent_bytes[6] == (1234U & 255U));
    assert(servo_set_position(432U, 50U, 0U));
    reject_abort = 1U;
    now += SERVO_TX_TIMEOUT_MS;
    servo_poll();
    now += SERVO_RETRY_MS;
    servo_poll();
    assert(tx_starts == 2U && sent_bytes[6] == (1234U & 255U) && move_pending);
    puts("PASS USART6 split RX replies, servo move mailbox, TX completion and failed-abort ownership");
    test_servo_calibration();
#else
    assert(motor_bus_x42s_transport_init() == HAL_OK);
    next_query_ms = 1000U;
    uint8_t padding[MOTOR_BUS_RX_DMA_SIZE-2U];
    memset(padding, 0xFF, sizeof(padding));
    rx_write(padding, sizeof(padding));
    motor_bus_x42s_parse_rx();
    const uint8_t frame[] = {CHASSIS_MOTOR_ADDR_0, X42S_READ_RPM, 0, 0, 123, X42S_FRAME_END};
    rx_write(frame, sizeof(frame));
    RX_EVENT();
    motor_bus_x42s_parse_rx();
    int16_t rpm;
    uint32_t stamp;
    assert(motor_bus_x42s_get_rpm(CHASSIS_MOTOR_ADDR_0, &rpm, &stamp) && rpm == 123);
    for (unsigned i = 0; i < 3U; ++i) rx_write(padding, sizeof(padding));
    assert(rx_restart_req);
    service_bus();
    assert(rx_aborting);
    service_bus();
    assert(!rx_restart_req && !rx_aborting);
    assert(rx_head == rx_tail && rx_frame_used == 0U);
    rx_write(frame, sizeof(frame));
    motor_bus_x42s_parse_rx();
    assert(motor_bus_x42s_get_rpm(CHASSIS_MOTOR_ADDR_0, &rpm, &stamp) && rpm == 123);
    motor_bus_x42s_stats_t stats;
    motion_blocked_mask = (1UL << ARM_Z_MOTOR_ADDR) | (1UL << ARM_X_MOTOR_ADDR);
    assert(!motor_bus_x42s_chassis_motion_blocked());
    motor_bus_x42s_get_stats(&stats);
    assert(stats.motion_blocked != 0U);
    motion_blocked_mask = 1UL << CHASSIS_MOTOR_ADDR_0;
    assert(motor_bus_x42s_chassis_motion_blocked());
    motion_blocked_mask = 0U;
    puts("PASS USART3 circular DMA wrap, duplicate callback, overflow and restart");
    puts("PASS shared-bus motion block is isolated from arm addresses 5/6");
    test_chassis_exchange();
    test_arm_homing_exchange();

    uint8_t vel_starts = tx_starts;
    assert(motor_bus_x42s_set_velocity_x10(7U, -125, 320U, 0U) == HAL_OK);
    bus_tick(1U);
    assert(tx_starts == vel_starts + 1U && sent_bytes[0] == 7U &&
           sent_bytes[1] == X42S_VELOCITY && sent_bytes[2] == 1U &&
           sent_bytes[5] == 0U && sent_bytes[6] == 125U);
    complete_dma(2U);
    assert(motor_bus_x42s_set_velocity_x10(7U, 0, 320U, 0U) == HAL_OK);
    bus_tick(1U);
    assert(tx_starts == vel_starts + 2U && sent_bytes[0] == 7U &&
           sent_bytes[1] == X42S_STOP);
    complete_dma(2U);
    puts("PASS X42S 0.1-RPM velocity_x10 0xF6/0xFE frame queuing");
#endif
    return 0;
}
