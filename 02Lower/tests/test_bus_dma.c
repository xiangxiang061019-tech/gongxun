/* Exercise the DMA byte ring and transfer ownership in the actual UART drivers. */
#include <assert.h>
#include <stdio.h>

#ifdef TEST_SERVO_DMA
#include "../APP/servo/servo_bus.c"
#define TEST_UART huart6
#define RX_EVENT() servo_rx_chunk(0U)
#else
#include "../APP/motor_bus/motor_bus_x42s.c"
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
static uint8_t delay_sync_ack;

#ifndef TEST_SERVO_DMA
static uint8_t drop_sync_ack, drop_velocity_ack;
static void rx_write(const uint8_t *data, uint16_t len);
uint8_t safety_is_estop(void) { return 0U; }
#endif

uint32_t HAL_GetTick(void)
{
    if (delay_sync_ack != 0U && --delay_sync_ack == 0U)
        now += MOTOR_BUS_CONTROL_ACK_MS + 1U;
    return now;
}
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1U; }
void __enable_irq(void) { mask = 0U; }
void __set_PRIMASK(uint32_t key) { mask = key; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart) { (void)uart; return HAL_OK; }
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
#ifndef TEST_SERVO_DMA
    if ((buffer[1] == X42S_SYNC && drop_sync_ack) ||
        (buffer[1] == X42S_VELOCITY && drop_velocity_ack)) {
        delay_sync_ack = 3U;
    } else if (buffer[1] == X42S_SYNC || buffer[1] == X42S_STOP) {
        uint8_t address = buffer[1] == X42S_SYNC ? MOTOR_BUS_X42S_SYNC_ACK_ADDR : buffer[0];
        const uint8_t ack[] = {address, buffer[1], 0x02U, X42S_FRAME_END};
        rx_write(ack, sizeof(ack));
    }
#endif
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *uart)
{
    (void)uart;
    return reject_abort ? HAL_TIMEOUT : HAL_OK;
}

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
static void test_sync_query_gap(void)
{
    const uint8_t sync[] = {0U, X42S_SYNC, 0x66U, X42S_FRAME_END};
    uint8_t stop[X42S_STOP_SIZE];

    tx_task_id = osThreadGetId();
    next_query_ms = 0U;
    now = 1000U;
    assert(worker_send(sync, sizeof(sync), now, MOTOR_BUS_SEND_SYNC, NULL) == HAL_OK);
    assert(next_query_ms == 1004U);

    motor_bus_stop_frame(stop, CHASSIS_MOTOR_ADDR_0, X42S_EXECUTE_NOW);
    uint8_t starts_before_stop = tx_starts;
    assert(worker_send(stop, sizeof(stop), now, MOTOR_BUS_SEND_ACK, NULL) == HAL_OK);
    assert(tx_starts == starts_before_stop + 1U && sent_bytes[1] == X42S_STOP);
    assert(now == 1000U && next_query_ms == 1004U);

    now = 1010U;
    next_query_ms = 1018U;
    assert(worker_send(sync, sizeof(sync), now, MOTOR_BUS_SEND_SYNC, NULL) == HAL_OK);
    assert(next_query_ms == 1018U);

    now = UINT32_MAX - 2U;
    next_query_ms = UINT32_MAX - 1U;
    assert(worker_send(sync, sizeof(sync), now, MOTOR_BUS_SEND_SYNC, NULL) == HAL_OK);
    assert(next_query_ms == 1U);
    puts("PASS USART3 sync query gap, later deadline, tick wrap and stop bypass");
}

static void test_sync_ack_is_optional(void)
{
    const uint8_t sync[] = {0U, X42S_SYNC, 0x66U, X42S_FRAME_END};
    uint32_t misses = optional_ack_misses;

    drop_sync_ack = 1U;
    now = 2000U;
    assert(worker_send(sync, sizeof(sync), now, MOTOR_BUS_SEND_SYNC, NULL) == HAL_OK);
    assert(optional_ack_misses == misses + 1U);
    drop_sync_ack = 0U;
    puts("PASS lost sync ACK does not fault an already transmitted wheel start");
}

static void test_velocity_ack_is_optional(void)
{
    uint8_t velocity[X42S_VELOCITY_SIZE];
    uint32_t misses = optional_ack_misses;

    motor_bus_velocity_frame(velocity, CHASSIS_MOTOR_ADDR_0, 0U, 100U, 300U,
                             X42S_PRELOAD);
    drop_velocity_ack = 1U;
    now = 3000U;
    assert(worker_send(velocity, sizeof(velocity), now, MOTOR_BUS_SEND_PRELOAD,
                       NULL) == HAL_OK);
    assert(optional_ack_misses == misses + 1U);
    drop_velocity_ack = 0U;
    puts("PASS lost velocity ACK leaves motion to wheel-speed supervision");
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
    puts("PASS servo torque mailbox and three-point gripper calibration");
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
    assert(motor_bus_x42s_start_rx_dma());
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
    assert(motor_bus_x42s_start_rx_dma() && !rx_restart_req);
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
    test_sync_query_gap();
    test_sync_ack_is_optional();
    test_velocity_ack_is_optional();
#endif
    return 0;
}
