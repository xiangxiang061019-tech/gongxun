/* USART6: one task owns the servo protocol and TX DMA. RX ISR buffers bytes. */
#include "servo/servo_bus.h"
#include "system/uart_abort.h"
#include "config/config_app.h"
#include "safety/safety_monitor.h"
#include "usart.h"
#include "cmsis_os.h"
#include "main.h"

#include <string.h>

#if SERVO_ENABLE

#define SERVO_RX_DMA_SIZE 64U
#define SERVO_RX_RING_SIZE 128U
#define SERVO_REPLY_TIMEOUT_MS 20U
#define SERVO_RX_RESTART_MS 20U
#define SERVO_TX_TIMEOUT_MS 10U
#define SERVO_WAKE_FLAG 1U
#define SERVO_LINK_TIMEOUT_MS 1000U

typedef enum
{
    SERVO_REQ_NONE = 0,
    SERVO_REQ_PING,
    SERVO_REQ_MOVE,
    SERVO_REQ_AUX_MOVE,
    SERVO_REQ_TORQUE,
    SERVO_REQ_TELEMETRY,
    SERVO_REQ_CURRENT
} servo_req_t;

static uint8_t servo_id;
static uint8_t dma_rx_buf[SERVO_RX_DMA_SIZE];
static uint16_t rx_dma_position;
static volatile uint8_t rx_armed;

static uint8_t rx_ring[SERVO_RX_RING_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

/* 解析状态机 */
static uint8_t frame_buf[20];
static uint8_t frame_len;
static uint8_t frame_need;

/* 缓存与请求 */
static servo_req_t active_req, next_poll;
static uint16_t pending_pos, pending_speed;
static uint8_t aux_servo_id, active_aux_id;
static uint16_t aux_pending_pos, aux_pending_speed;
static volatile uint8_t move_pending, aux_move_pending, torque_pending;
static volatile uint8_t pending_torque_level, active_torque_level;
static volatile uint8_t torque_enabled;
static osThreadId_t servo_thread;
static uint8_t tx_buffer[16];
static volatile uint8_t tx_active, tx_done;
static uint8_t tx_quarantined;
static uart_abort_t servo_rx_abort, servo_tx_abort;
static uint32_t tx_started_ms, rx_retry_ms;
static uint32_t request_ms;
static uint32_t position_ms;
static uint16_t position_raw;
static volatile uint8_t position_valid;
static servo_telemetry_t telemetry;
static volatile uint32_t telemetry_ms;
static volatile uint16_t servo_zero_raw;   /* 角度零点（raw） */
static volatile uint8_t servo_zero_valid;  /* 零点是否已设置 */

typedef struct
{
    uint16_t point_raw[SERVO_CAL_POINT_COUNT];
    uint8_t active;
    uint8_t valid;
    uint8_t captured_mask;
    uint8_t last_result;
    uint8_t last_error;
    uint8_t point_order;
} servo_calibration_state_t;

static volatile servo_calibration_state_t calibration;
static volatile uint8_t last_error;
static volatile uint32_t last_reply_ms;
static volatile uint8_t have_reply;
static uint32_t last_poll_ms;
static uint32_t next_attempt_ms;
static uint32_t cur_baud;

static volatile uint16_t tx_count;
static volatile uint16_t rx_count;
static volatile uint16_t rx_bytes;
static volatile uint8_t rx_last_byte;

/* ---------------- 接收：DMA + 空闲中断 ---------------- */

static volatile uint8_t servo_rx_restart_req;
static volatile uint32_t req_baud;      /* 待切换的波特率（由 servoTask 执行） */
static volatile uint8_t req_baud_valid; /* 1 = ISR 请求在任务上下文重启接收 */
static volatile uint8_t req_id, req_id_valid;

static void servo_wake(void)
{
    if (servo_thread != NULL) (void)osThreadFlagsSet(servo_thread, SERVO_WAKE_FLAG);
}

static uint8_t servo_start_rx(void)
{
    rx_armed = 0U;
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    rx_head = rx_tail = rx_dma_position = frame_len = frame_need = 0U;
    servo_rx_restart_req = 0U;
    rx_armed = 1U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, dma_rx_buf, sizeof(dma_rx_buf)) == HAL_OK) return 1U;
    rx_armed = 0U;
    servo_rx_restart_req = 1U;
    return 0U;
}

void servo_rx_error(void)
{
    servo_rx_restart_req = 1U;
    servo_wake();
}

void servo_rx_chunk(uint16_t size)
{
    (void)size;
    if (rx_armed && !servo_rx_restart_req) {
        uint16_t pos = (uint16_t)((SERVO_RX_DMA_SIZE - __HAL_DMA_GET_COUNTER(huart6.hdmarx)) % SERVO_RX_DMA_SIZE);
        while (rx_dma_position != pos) {
            uint16_t next = (uint16_t)((rx_head + 1U) % SERVO_RX_RING_SIZE);
            if (next == rx_tail) {
                servo_rx_restart_req = 1U;
                break;
            }
            rx_last_byte = dma_rx_buf[rx_dma_position];
            rx_ring[rx_head] = rx_last_byte;
            rx_dma_position = (uint16_t)((rx_dma_position + 1U) % SERVO_RX_DMA_SIZE);
            rx_bytes++;
            rx_head = next;
        }
    }
    servo_wake();
}

void servo_tx_complete(void)
{
    if (tx_active) tx_done = 1U;
    servo_wake();
}

void servo_tx_aborted(void)
{
    servo_tx_abort.completed = 1U;
    servo_wake();
}

void servo_rx_aborted(void)
{
    servo_rx_abort.completed = 1U;
    servo_wake();
}

static uint8_t tx_frame(const uint8_t *frame, uint16_t len)
{
    memcpy(tx_buffer, frame, len);
    tx_started_ms = HAL_GetTick();
    tx_done = 0U;
    tx_active = 1U;
    if (HAL_UART_Transmit_DMA(&huart6, tx_buffer, len) != HAL_OK) return 0U;
    tx_count++;
    return 1U;
}

static uint8_t frame_checksum(const uint8_t *frame, uint8_t len)
{
    uint8_t i;
    uint8_t sum = 0U;

    for (i = 2U; i < len; ++i) /* 跳过两个 0xFF，从 ID 开始累加 */
        sum = (uint8_t)(sum + frame[i]);
    return (uint8_t)(~sum);
}

static uint8_t send_command_id(uint8_t id, uint8_t cmd, const uint8_t *data, uint8_t data_len)
{
    uint8_t frame[16];
    uint8_t n = 0U;
    uint8_t i;

    frame[n++] = 0xFFU;
    frame[n++] = 0xFFU;
    frame[n++] = id;
    frame[n++] = (uint8_t)(data_len + 2U); /* LEN = CMD(1)+DATA+CHK(1) */
    frame[n++] = cmd;
    for (i = 0U; i < data_len; ++i)
        frame[n++] = data[i];
    frame[n] = frame_checksum(frame, n);
    n++;
    return tx_frame(frame, n);
}

static uint8_t send_command(uint8_t cmd, const uint8_t *data, uint8_t data_len)
{
    return send_command_id(servo_id, cmd, data, data_len);
}

static uint8_t send_move_id(uint8_t id, uint16_t pos, uint16_t speed, uint16_t time_ms)
{
    uint8_t data[7];

    if (pos > SERVO_POS_MAX)
        pos = SERVO_POS_MAX;
    data[0] = (uint8_t)SERVO_REG_GOAL_POS; /* 0x2A */
    data[1] = (uint8_t)(pos & 0xFFU);
    data[2] = (uint8_t)(pos >> 8U);
    data[3] = (uint8_t)(time_ms & 0xFFU);
    data[4] = (uint8_t)(time_ms >> 8U);
    data[5] = (uint8_t)(speed & 0xFFU);
    data[6] = (uint8_t)(speed >> 8U);
    return send_command_id(id, SERVO_CMD_WRITE, data, sizeof(data));
}

static uint8_t send_move(uint16_t pos, uint16_t speed, uint16_t time_ms)
{
    return send_move_id(servo_id, pos, speed, time_ms);
}

static uint8_t send_torque(uint8_t enabled)
{
    uint8_t data[2];

    data[0] = (uint8_t)SERVO_REG_TORQUE_EN;
    data[1] = (enabled == SERVO_TORQUE_MIDPOINT) ? SERVO_TORQUE_MIDPOINT : (enabled ? 1U : 0U);
    return send_command(SERVO_CMD_WRITE, data, sizeof(data));
}

static uint8_t send_read_block(uint8_t addr, uint8_t len)
{
    uint8_t frame[8];

    frame[0] = 0xFFU;
    frame[1] = 0xFFU;
    frame[2] = servo_id;
    frame[3] = 0x04U;
    frame[4] = SERVO_CMD_READ;
    frame[5] = addr;
    frame[6] = len;
    frame[7] = frame_checksum(frame, 7U);
    return tx_frame(frame, 8U);
}

static uint8_t send_ping(void)
{
    return send_command(SERVO_CMD_PING, NULL, 0U);
}

/* ---------------- 解析应答 ---------------- */

static void handle_reply(const uint8_t *frame, uint8_t len)
{
    uint8_t cmd_or_error;
    uint8_t payload_len;

    if (len < 6U || active_req == SERVO_REQ_NONE) return;
    uint8_t expected_id = (active_req == SERVO_REQ_AUX_MOVE) ? active_aux_id : servo_id;
    if (frame[2] != expected_id) return;
    if (frame_checksum(frame, (uint8_t)(len - 1U)) != frame[len - 1U])
        return;
    payload_len = (uint8_t)(frame[3] - 2U);
    if ((active_req == SERVO_REQ_TELEMETRY && payload_len != 11U) ||
        (active_req == SERVO_REQ_CURRENT && payload_len != 2U) ||
        ((active_req == SERVO_REQ_PING ||
          active_req == SERVO_REQ_MOVE ||
          active_req == SERVO_REQ_AUX_MOVE ||
          active_req == SERVO_REQ_TORQUE) && payload_len != 0U)) return;
    rx_count++;
    if (active_req == SERVO_REQ_AUX_MOVE) {
        active_req = SERVO_REQ_NONE;
        return;
    }
    last_reply_ms = HAL_GetTick();
    have_reply = 1U;
    cmd_or_error = frame[4];

    /* 读位置应答：FF FF ID 04 00 posL posH CHK */
    /* 遥测块（0x38 起 11 字节）：位置/速度/负载/电压/温度/异步/错误/移动 */
    if (active_req == SERVO_REQ_TELEMETRY)
    {
        const uint8_t *d = frame + 5U;
        telemetry.position = (uint16_t)(d[0] | ((uint16_t)d[1] << 8U));
        telemetry.speed = (int16_t)(d[2] | ((uint16_t)d[3] << 8U));
        telemetry.load = (int16_t)(d[4] | ((uint16_t)d[5] << 8U));
        telemetry.voltage = d[6];
        telemetry.temperature = d[7];
        telemetry.err_status = d[9];
        telemetry.moving = d[10];
        telemetry.valid = 1U;
        telemetry_ms = HAL_GetTick();
        telemetry.age_ms = 0U;
        position_raw = telemetry.position;
        position_ms = telemetry_ms;
        position_valid = 1U;
        next_poll = SERVO_REQ_CURRENT;
        active_req = SERVO_REQ_NONE;
        return;
    }
    /* 电流（0x45 起 2 字节，1mA） */
    if (active_req == SERVO_REQ_CURRENT)
    {
        telemetry.current_ma = (uint16_t)(frame[5] | ((uint16_t)frame[6] << 8U));
        telemetry.age_ms = HAL_GetTick() - telemetry_ms;
        active_req = SERVO_REQ_NONE;
        return;
    }
    if (active_req == SERVO_REQ_TORQUE)
    {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        if (cmd_or_error == 0U) {
            if (active_torque_level == SERVO_TORQUE_MIDPOINT) {
                position_valid = 0U;
                telemetry.valid = 0U;
                next_poll = SERVO_REQ_TELEMETRY;
                calibration.captured_mask = 0U;
                calibration.valid = 0U;
                calibration.point_order = 0U;
            } else {
                torque_enabled = active_torque_level;
            }
            calibration.last_result = SERVO_CAL_RESULT_TORQUE;
            calibration.last_error = SERVO_CAL_ERROR_NONE;
        } else {
            last_error = cmd_or_error;
            calibration.last_result = SERVO_CAL_RESULT_REJECTED;
            calibration.last_error = SERVO_CAL_ERROR_MODE;
        }
        __set_PRIMASK(irq);
        active_req = SERVO_REQ_NONE;
        return;
    }
    last_error = cmd_or_error;
    active_req = SERVO_REQ_NONE;
}

static void parse_byte(uint8_t byte)
{
    if (frame_len == 0U)
    {
        if (byte == 0xFFU)
            frame_len = 1U;
        return;
    }
    if (frame_len == 1U)
    {
        if (byte == 0xFFU)
            frame_len = 2U;
        else
            frame_len = 0U;
        return;
    }
    if (frame_len >= sizeof(frame_buf))
    {
        frame_len = 0U;
        return;
    }
    frame_buf[frame_len++] = byte;
    if (frame_len == 3U)
        return;
    if (frame_len == 4U)
    {
        if (byte > (sizeof(frame_buf) - 4U) || byte < 2U)
        {
            frame_len = 0U;
            return;
        }
        frame_need = (uint8_t)(4U + byte);
        return;
    }
    if (frame_len == frame_need)
    {
        handle_reply(frame_buf, frame_need);
        frame_len = 0U;
        frame_need = 0U;
    }
}

/* ---------------- 对外接口 ---------------- */

static void servo_init(void)
{
    servo_id = SERVO_ID;
    memset(&telemetry, 0, sizeof(telemetry));
    next_poll = SERVO_REQ_PING;
    last_poll_ms = next_attempt_ms = rx_retry_ms = HAL_GetTick();
    active_req = SERVO_REQ_NONE;
    servo_rx_abort = servo_tx_abort = (uart_abort_t){0};
    rx_head = 0U;
    rx_tail = 0U;
    frame_len = 0U;
    frame_need = 0U;
    position_valid = 0U;
    have_reply = 0U;
    move_pending = 0U;
    aux_move_pending = 0U;
    aux_servo_id = SERVO_TRAY_ID;
    active_aux_id = SERVO_TRAY_ID;
    torque_pending = 0U;
    pending_torque_level = 0U;
    active_torque_level = 0U;
    torque_enabled = 0U;
    memset((void *)&calibration, 0, sizeof(calibration));
    cur_baud = huart6.Init.BaudRate;
    servo_rx_restart_req = 1U;
}

uint8_t servo_set_position(uint16_t pos, uint16_t speed, uint16_t time_ms)
{
    if (pos > SERVO_POS_MAX)
        pos = SERVO_POS_MAX;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    pending_pos = pos;
    pending_speed = speed;
    move_pending = 1U;
    __set_PRIMASK(irq);
    (void)time_ms; /* Existing positioning command uses the servo speed field. */
    servo_wake();
    return 1U;
}

uint8_t servo_set_aux_position(uint8_t id, uint16_t pos, uint16_t speed, uint16_t time_ms)
{
    if (id == 0U || id >= 254U)
        return 0U;
    if (pos > SERVO_POS_MAX)
        pos = SERVO_POS_MAX;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    aux_servo_id = id;
    aux_pending_pos = pos;
    aux_pending_speed = speed;
    aux_move_pending = 1U;
    __set_PRIMASK(irq);
    (void)time_ms;
    servo_wake();
    return 1U;
}

void servo_set_torque(uint8_t enabled)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    pending_torque_level = enabled ? 1U : 0U;
    torque_pending = 1U;
    __set_PRIMASK(irq);
    servo_wake();
}

void servo_calibrate_midpoint(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    pending_torque_level = SERVO_TORQUE_MIDPOINT;
    torque_pending = 1U;
    __set_PRIMASK(irq);
    servo_wake();
}

uint8_t servo_get_torque_enabled(void)
{
    return torque_enabled;
}

static uint8_t calibration_points_valid(uint16_t closed_raw,
                                        uint16_t center_raw,
                                        uint16_t open_raw,
                                        uint8_t *point_order)
{
    int32_t closed_center =
        (int32_t)center_raw - (int32_t)closed_raw;
    int32_t center_open =
        (int32_t)open_raw - (int32_t)center_raw;

    if ((closed_center >= (int32_t)SERVO_CAL_MIN_DELTA_RAW &&
         center_open >= (int32_t)SERVO_CAL_MIN_DELTA_RAW))
    {
        if (point_order != NULL)
            *point_order = 1U;
        return 1U;
    }
    if ((-closed_center >= (int32_t)SERVO_CAL_MIN_DELTA_RAW &&
         -center_open >= (int32_t)SERVO_CAL_MIN_DELTA_RAW))
    {
        if (point_order != NULL)
            *point_order = 2U;
        return 1U;
    }
    if (point_order != NULL)
        *point_order = 0U;
    return 0U;
}

static uint8_t calibration_validate_locked(void)
{
    uint8_t order = 0U;

    if (calibration.captured_mask != SERVO_CAL_POINT_MASK)
    {
        calibration.valid = 0U;
        calibration.point_order = 0U;
        return 0U;
    }
    if (!calibration_points_valid(
            calibration.point_raw[SERVO_CAL_POINT_CLOSED],
            calibration.point_raw[SERVO_CAL_POINT_CENTER],
            calibration.point_raw[SERVO_CAL_POINT_OPEN],
            &order))
    {
        calibration.valid = 0U;
        calibration.point_order = 0U;
        calibration.last_error = SERVO_CAL_ERROR_ORDER;
        return 0U;
    }
    calibration.valid = 1U;
    calibration.point_order = order;
    calibration.last_error = SERVO_CAL_ERROR_NONE;
    return 1U;
}

void servo_calibration_enter(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    calibration.active = 1U;
    calibration.last_result = SERVO_CAL_RESULT_ENTERED;
    calibration.last_error = SERVO_CAL_ERROR_NONE;
    __set_PRIMASK(irq);
}

void servo_calibration_exit(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    calibration.active = 0U;
    calibration.last_result = SERVO_CAL_RESULT_EXITED;
    calibration.last_error = SERVO_CAL_ERROR_NONE;
    __set_PRIMASK(irq);
    if (torque_enabled == 0U)
        servo_set_torque(1U);
}

uint8_t servo_calibration_capture(uint8_t point)
{
    uint16_t pos = 0U;
    uint32_t age = 0U;
    servo_telemetry_t tel;
    uint8_t telemetry_valid;

    if (point >= SERVO_CAL_POINT_COUNT)
    {
        servo_calibration_reject(SERVO_CAL_ERROR_SLOT);
        return 0U;
    }
    if (calibration.active == 0U)
    {
        servo_calibration_reject(SERVO_CAL_ERROR_MODE);
        return 0U;
    }
    if (!servo_get_position(&pos, &age))
    {
        servo_calibration_reject(SERVO_CAL_ERROR_POSITION);
        return 0U;
    }
    if (age > SERVO_CAL_POSITION_MAX_AGE_MS)
    {
        servo_calibration_reject(SERVO_CAL_ERROR_STALE);
        return 0U;
    }
    if (pos > SERVO_POS_MAX)
    {
        servo_calibration_reject(SERVO_CAL_ERROR_RANGE);
        return 0U;
    }
    memset(&tel, 0, sizeof(tel));
    telemetry_valid = servo_get_telemetry(&tel);
    if (telemetry_valid == 0U || tel.moving != 0U)
    {
        servo_calibration_reject(SERVO_CAL_ERROR_MOVING);
        return 0U;
    }
    {
        uint32_t irq = __get_PRIMASK();
        uint8_t valid;
        __disable_irq();
        calibration.point_raw[point] = pos;
        calibration.captured_mask |= (uint8_t)(1U << point);
        calibration.last_result = SERVO_CAL_RESULT_CAPTURED;
        calibration.last_error = SERVO_CAL_ERROR_NONE;
        valid = calibration_validate_locked();
        __set_PRIMASK(irq);
        return valid;
    }
}

uint8_t servo_calibration_set_points(uint8_t mask, uint16_t closed_raw,
                                     uint16_t center_raw, uint16_t open_raw)
{
    uint16_t values[SERVO_CAL_POINT_COUNT] = {
        closed_raw, center_raw, open_raw
    };
    uint8_t valid;

    if ((mask & (uint8_t)~SERVO_CAL_POINT_MASK) != 0U)
    {
        servo_calibration_reject(SERVO_CAL_ERROR_RANGE);
        return 0U;
    }
    mask &= SERVO_CAL_POINT_MASK;
    for (uint8_t i = 0U; i < SERVO_CAL_POINT_COUNT; ++i)
    {
        if ((mask & (uint8_t)(1U << i)) != 0U &&
            values[i] > SERVO_POS_MAX)
        {
            servo_calibration_reject(SERVO_CAL_ERROR_RANGE);
            return 0U;
        }
    }
    {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        for (uint8_t i = 0U; i < SERVO_CAL_POINT_COUNT; ++i)
        {
            if ((mask & (uint8_t)(1U << i)) != 0U)
                calibration.point_raw[i] = values[i];
        }
        calibration.captured_mask = mask;
        calibration.last_result = SERVO_CAL_RESULT_RESTORED;
        calibration.last_error = SERVO_CAL_ERROR_NONE;
        valid = calibration_validate_locked();
        if (!valid && mask == SERVO_CAL_POINT_MASK)
            calibration.last_result = SERVO_CAL_RESULT_REJECTED;
        __set_PRIMASK(irq);
    }
    return valid;
}

uint8_t servo_calibration_apply(uint8_t point, uint16_t speed)
{
    uint16_t pos;

    if (point >= SERVO_CAL_POINT_COUNT)
    {
        servo_calibration_reject(SERVO_CAL_ERROR_SLOT);
        return 0U;
    }
    {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        pos = calibration.point_raw[point];
        if ((calibration.captured_mask & (uint8_t)(1U << point)) == 0U)
        {
            calibration.last_result = SERVO_CAL_RESULT_REJECTED;
            calibration.last_error = SERVO_CAL_ERROR_SLOT;
            __set_PRIMASK(irq);
            return 0U;
        }
        calibration.last_result = SERVO_CAL_RESULT_APPLIED;
        calibration.last_error = SERVO_CAL_ERROR_NONE;
        __set_PRIMASK(irq);
    }
    servo_set_torque(1U);
    return servo_set_position(pos, speed, 0U);
}

void servo_calibration_clear(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0U; i < SERVO_CAL_POINT_COUNT; ++i)
        calibration.point_raw[i] = 0U;
    calibration.captured_mask = 0U;
    calibration.valid = 0U;
    calibration.point_order = 0U;
    calibration.last_result = SERVO_CAL_RESULT_CLEARED;
    calibration.last_error = SERVO_CAL_ERROR_NONE;
    __set_PRIMASK(irq);
}

void servo_calibration_reject(uint8_t error)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    calibration.last_result = SERVO_CAL_RESULT_REJECTED;
    calibration.last_error = error;
    __set_PRIMASK(irq);
}

void servo_calibration_get_status(servo_calibration_status_t *out)
{
    uint16_t pos = 0U;
    uint32_t age = 0U;

    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    (void)servo_get_position(&pos, &age);
    {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        out->current_raw = pos;
        out->closed_raw =
            calibration.point_raw[SERVO_CAL_POINT_CLOSED];
        out->center_raw =
            calibration.point_raw[SERVO_CAL_POINT_CENTER];
        out->open_raw =
            calibration.point_raw[SERVO_CAL_POINT_OPEN];
        out->position_age_ms =
            (uint16_t)(age > 0xFFFFU ? 0xFFFFU : age);
        out->active = calibration.active;
        out->valid = calibration.valid;
        out->captured_mask = calibration.captured_mask;
        out->last_result = calibration.last_result;
        out->last_error = calibration.last_error;
        out->torque_enabled = torque_enabled;
        out->point_order = calibration.point_order;
        __set_PRIMASK(irq);
    }
}

uint8_t servo_get_position(uint16_t *pos, uint32_t *age_ms)
{
    if (position_valid == 0U || pos == NULL)
        return 0U;
    *pos = position_raw;
    if (age_ms != NULL)
        *age_ms = HAL_GetTick() - position_ms;
    return 1U;
}

void servo_set_zero_now(void)
{
    if (position_valid != 0U)
    {
        servo_zero_raw = position_raw;
        servo_zero_valid = 1U;
    }
}

uint8_t servo_get_zero(uint16_t *raw)
{
    if (raw != NULL)
        *raw = servo_zero_raw;
    return servo_zero_valid;
}

int16_t servo_get_rel_deg_x10(void)
{
    int32_t delta;

    if (servo_zero_valid == 0U || position_valid == 0U)
        return 0;
    delta = (int16_t)((int32_t)position_raw - (int32_t)servo_zero_raw);
    return (int16_t)((delta * 3600) / 4096);
}

uint8_t servo_get_telemetry(servo_telemetry_t *out)
{
    uint32_t primask;
    uint8_t valid;

    if (out == NULL)
        return 0U;
    /* 跨任务读取：短暂关中断保证结构体一致 */
    primask = __get_PRIMASK();
    __disable_irq();
    *out = telemetry;
    valid = telemetry.valid;
    __set_PRIMASK(primask);
    return valid;
}

void servo_set_id(uint8_t id)
{
    req_id = id;
    req_id_valid = 1U;
    servo_wake();
}

/* 内部实现：只能在 servoTask 上下文执行（会重配 USART6 并重启 DMA 接收） */
static void servo_apply_baud(uint32_t baud)
{
    uint32_t pclk = HAL_RCC_GetPCLK2Freq();

    if (baud == 0U)
        return;
    __HAL_UART_DISABLE(&huart6);
    huart6.Init.BaudRate = baud;
    huart6.Instance->BRR = UART_BRR_SAMPLING16(pclk, baud);
    __HAL_UART_ENABLE(&huart6);
    cur_baud = baud;
    servo_rx_restart_req = 1U;
    have_reply = 0U;
    tx_count = 0U;
    rx_count = 0U;
    rx_bytes = 0U;
}

/* 公共 API：只登记请求，由 servoTask 串行执行，避免与轮询线程并发操作 HAL */
void servo_set_baud_fast(uint32_t baud)
{
    if (baud == 0U)
        return;
    req_baud = baud;
    req_baud_valid = 1U;
    servo_wake();
}


void servo_reset_counters(void)
{
    tx_count = 0U;
    rx_count = 0U;
    rx_bytes = 0U;
}

void servo_get_counters(uint16_t *tx, uint16_t *rx)
{
    if (tx != NULL)
        *tx = tx_count;
    if (rx != NULL)
        *rx = rx_count;
}

void servo_get_raw(uint16_t *bytes, uint8_t *last)
{
    if (bytes != NULL)
        *bytes = rx_bytes;
    if (last != NULL)
        *last = rx_last_byte;
}

uint32_t servo_get_baud(void)
{
    return cur_baud;
}

void servo_get_status(uint8_t *is_online, uint8_t *error_last)
{
    if (is_online != NULL)
        *is_online = have_reply && HAL_GetTick() - last_reply_ms < SERVO_LINK_TIMEOUT_MS;
    if (error_last != NULL)
        *error_last = last_error;
}

static void servo_poll(void)
{
    uint32_t now = HAL_GetTick();
    if (tx_quarantined) return;
    if (tx_active) {
        if (servo_tx_abort.pending || !tx_done) {
            if (!servo_tx_abort.pending &&
                now - tx_started_ms < SERVO_TX_TIMEOUT_MS) return;
            HAL_StatusTypeDef result = uart_abort_step(&servo_tx_abort, &huart6,
                HAL_UART_AbortTransmit_IT, now, SERVO_TX_TIMEOUT_MS);
            if (result == HAL_BUSY) return;
            if (result != HAL_OK) {
                tx_quarantined = 1U;
                return;
            }
            active_req = SERVO_REQ_NONE;
            next_attempt_ms = now + SERVO_RETRY_MS;
        }
        tx_active = tx_done = 0U;
    }

    if (active_req == SERVO_REQ_NONE && (req_id_valid || req_baud_valid)) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        uint32_t baud = req_baud_valid ? req_baud : 0U;
        if (req_id_valid) servo_id = req_id;
        req_id_valid = req_baud_valid = 0U;
        __set_PRIMASK(irq);
        if (baud) servo_apply_baud(baud);
        servo_rx_restart_req = 1U;
        have_reply = position_valid = telemetry.valid = 0U;
        next_poll = SERVO_REQ_PING;
    }
    if (servo_rx_restart_req) {
        if (!servo_rx_abort.pending) {
            if ((int32_t)(now - rx_retry_ms) < 0) return;
            if (active_req != SERVO_REQ_NONE) next_attempt_ms = now + SERVO_RETRY_MS;
            active_req = SERVO_REQ_NONE;
            rx_retry_ms = now + SERVO_RX_RESTART_MS;
        }
        rx_armed = 0U;
        if (uart_abort_step(&servo_rx_abort, &huart6, HAL_UART_AbortReceive_IT,
                            now, SERVO_TX_TIMEOUT_MS) != HAL_OK) return;
        if (!servo_start_rx()) return;
    }

    for (uint16_t budget = SERVO_RX_RING_SIZE; budget && !servo_rx_restart_req && rx_tail != rx_head; --budget) {
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % SERVO_RX_RING_SIZE);
        parse_byte(byte);
    }

    if (active_req != SERVO_REQ_NONE) {
        if (now - request_ms < SERVO_REPLY_TIMEOUT_MS) return;
        active_req = SERVO_REQ_NONE;
        next_attempt_ms = now + SERVO_RETRY_MS;
    }
    if (servo_rx_restart_req || now - last_poll_ms < SERVO_POLL_PERIOD_MS ||
        (int32_t)(now - next_attempt_ms) < 0) return;

    uint8_t sent;
    if (torque_pending) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        uint8_t enabled = pending_torque_level;
        torque_pending = 0U;
        active_torque_level = enabled;
        __set_PRIMASK(irq);
        active_req = SERVO_REQ_TORQUE;
        sent = send_torque(enabled);
    } else if (move_pending) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        uint16_t pos = pending_pos, speed = pending_speed;
        move_pending = 0U;
        __set_PRIMASK(irq);
        active_req = SERVO_REQ_MOVE;
        sent = send_move(pos, speed, 0U);
        position_valid = 0U;
    } else if (aux_move_pending) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        uint8_t id = aux_servo_id;
        uint16_t pos = aux_pending_pos, speed = aux_pending_speed;
        aux_move_pending = 0U;
        active_aux_id = id;
        __set_PRIMASK(irq);
        active_req = SERVO_REQ_AUX_MOVE;
        sent = send_move_id(id, pos, speed, 0U);
    } else {
        if (next_poll == SERVO_REQ_NONE && now - telemetry_ms >= SERVO_POSITION_POLL_MS)
            next_poll = SERVO_REQ_TELEMETRY;
        active_req = next_poll;
        next_poll = SERVO_REQ_NONE;
        switch (active_req) {
        case SERVO_REQ_PING: sent = send_ping(); break;
        case SERVO_REQ_TELEMETRY: sent = send_read_block(SERVO_REG_POSITION, 11U); break;
        case SERVO_REQ_CURRENT: sent = send_read_block(SERVO_REG_CURRENT, 2U); break;
        default: return;
        }
    }
    last_poll_ms = request_ms = next_attempt_ms = now;
    if (!sent) {
        active_req = SERVO_REQ_NONE;
        next_attempt_ms = now + SERVO_RETRY_MS;
    }
}

void servo_task(void *argument)
{
    (void)argument;
    servo_thread = osThreadGetId();
    servo_init();
    for (;;) {
        safety_beat(SAFETY_BEAT_SERVO);
        servo_poll();
        (void)osThreadFlagsWait(SERVO_WAKE_FLAG, osFlagsWaitAny, SERVO_POLL_PERIOD_MS);
    }
}

#endif /* SERVO_ENABLE */
