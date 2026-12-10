#include "robot_com.h"
#include "usart.h"
#include <string.h>
#include <float.h>
#include <stdio.h>
#include "crc8_crc16.h"

/* Protocol assumes binary32; enforce at compile time on the selected compiler. */
typedef char robot_float_format_check[(sizeof(float) == 4U && FLT_RADIX == 2 &&
    FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128) ? 1 : -1];
#define ROBOT_COMMAND_QUEUE_LEN 8U
static robot_com_para_t robot_com_para;
static uint8_t robot_com_receive_buffer;
static uint8_t robot_tx_data[ROBOT_TX_BUFFER_LEN];
static volatile uint8_t command_queue[ROBOT_COMMAND_QUEUE_LEN];
static volatile uint8_t command_head;
static volatile uint8_t command_tail;
static uint8_t receive_state;
static uint32_t header_tick;
static volatile uint8_t recover_pending;
static uint32_t last_send_tick;
#define ROBOT_TX_QUEUE_LEN 8U
typedef struct { uint8_t data[ROBOT_TX_BUFFER_LEN]; uint16_t length; uint8_t pose; } robot_tx_frame_t;
static robot_tx_frame_t tx_queue[ROBOT_TX_QUEUE_LEN];
static uint8_t tx_head, tx_tail, tx_count, tx_retry_wait, streaming;
static volatile uint8_t tx_active, tx_done, tx_recover_pending;
static uint32_t tx_started_tick, tx_retry_tick;
static char text_command[16];
static uint8_t text_length, text_overflow;
static uint32_t text_tick;
static uint8_t diagnostic_pending;

#if OPS9_TX_ASCII
/* Fixed-point formatting avoids bringing printf's floating-point engine into
 * the firmware. Wire units: millimetres, degrees, degrees/s, Celsius and
 * Kalman covariance, all with one decimal place. */
static uint8_t ascii_scaled(float value, double scale, int32_t *result)
{
    double scaled = (double)value * scale;
    double rounded = scaled < 0.0 ? scaled - 0.5 : scaled + 0.5;
    /* Also rejects NaN/Inf before the integer conversion. Exclude INT32_MIN
     * so taking the signed magnitude below is always defined. */
    if (!(rounded > -2147483648.0 && rounded < 2147483648.0)) return 0U;
    *result = (int32_t)rounded;
    return 1U;
}

static uint16_t ascii_unsigned(uint8_t *output, uint32_t value)
{
    uint8_t reverse[10];
    uint16_t length = 0U;
    uint16_t i;
    do
    {
        reverse[length++] = (uint8_t)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U);
    for (i = 0U; i < length; ++i) output[i] = reverse[length - i - 1U];
    return length;
}

static uint16_t ascii_fixed1(uint8_t *output, int32_t value)
{
    uint16_t length = 0U;
    uint32_t magnitude;
    if (value < 0) output[length++] = '-';
    magnitude = (uint32_t)(value < 0 ? -value : value);
    length += ascii_unsigned(output + length, magnitude / 10U);
    output[length++] = '.';
    output[length++] = (uint8_t)('0' + magnitude % 10U);
    return length;
}

static uint16_t ascii_finish(uint16_t length)
{
    uint8_t crc = get_CRC8_check_sum(robot_tx_data, length, 0xFFU);
    /* CRC covers the original ASCII payload up to the last sequence digit.
     * The checksum itself is three decimal digits. */
    robot_tx_data[length++] = ',';
    robot_tx_data[length++] = 'C';
    robot_tx_data[length++] = '=';
    robot_tx_data[length++] = (uint8_t)('0' + crc / 100U);
    robot_tx_data[length++] = (uint8_t)('0' + crc / 10U % 10U);
    robot_tx_data[length++] = (uint8_t)('0' + crc % 10U);
    robot_tx_data[length++] = '\r';
    robot_tx_data[length++] = '\n';
    robot_tx_data[length] = '\0'; /* For debugger display; not transmitted. */
    return length;
}

static uint16_t write_ascii_pose(const control_para_t *control)
{
    int32_t values[3];
    uint16_t length = 0U;
    uint8_t i;
    const uint8_t names[3] = {'X', 'Y', 'A'};
    if (ascii_scaled(control->chassis_pos.x, 10000.0, &values[0]) == 0U ||
        ascii_scaled(control->chassis_pos.y, 10000.0, &values[1]) == 0U ||
        ascii_scaled(control->chassis_pos.z, 1800.0 / (double)OPS9_PI, &values[2]) == 0U)
    {
        return 0U;
    }
    for (i = 0U; i < 3U; ++i)
    {
        if (i != 0U) robot_tx_data[length++] = ',';
        robot_tx_data[length++] = names[i];
        robot_tx_data[length++] = '=';
        length += ascii_fixed1(robot_tx_data + length, values[i]);
    }
    robot_tx_data[length++] = ',';
    robot_tx_data[length++] = 'N';
    robot_tx_data[length++] = '=';
    length += ascii_unsigned(robot_tx_data + length, robot_com_para.tx_sample_count);
    robot_com_para.Robot_TX_data.check_sum = get_CRC8_check_sum(robot_tx_data, length, 0xFFU);
    return ascii_finish(length); /* At most 65 bytes, plus a local NUL. */
}

static uint16_t write_ascii_imu(void)
{
    IMU_para_t imu;
    uint16_t length = 0U;
    int32_t values[4];
    uint8_t i;
    const char *names[4] = {"GZ=", "B=", "T=", "K="};
    IMU_get_snapshot(&imu);
    if (ascii_scaled(imu.gyro_z_dps, 10.0, &values[0]) == 0U ||
        ascii_scaled(imu.gyro_z_bias_dps, 10.0, &values[1]) == 0U ||
        ascii_scaled(imu.temperature_c, 10.0, &values[2]) == 0U ||
        ascii_scaled(imu.yaw_variance, 10.0, &values[3]) == 0U) return 0U;
    memcpy(robot_tx_data, "IMU", 3U);
    length = 3U;
    for (i = 0U; i < 4U; ++i)
    {
        size_t name_length = strlen(names[i]);
        robot_tx_data[length++] = ',';
        memcpy(robot_tx_data + length, names[i], name_length);
        length += (uint16_t)name_length;
        length += ascii_fixed1(robot_tx_data + length, values[i]);
    }
    memcpy(robot_tx_data + length, ",N=", 3U);
    length += 3U;
    length += ascii_unsigned(robot_tx_data + length, robot_com_para.tx_sample_count);
    return ascii_finish(length); /* At most 85 bytes, plus a local NUL. */
}
#else

static void write_float_le(uint8_t *destination, float value)
{
    uint32_t bits;
    uint8_t i;
    memcpy(&bits, &value, sizeof(bits));
    for (i = 0U; i < 4U; ++i)
    {
        destination[i] = (uint8_t)(bits >> (8U * i));
    }
}

#endif

static void tx_pop(void)
{
    if (tx_count != 0U)
    {
        tx_tail = (uint8_t)((tx_tail + 1U) % ROBOT_TX_QUEUE_LEN);
        --tx_count;
        robot_com_para.tx_queue_depth = tx_count;
    }
}

static uint8_t tx_enqueue(const uint8_t *data, uint16_t length, uint8_t pose)
{
    if (length == 0U || length >= ROBOT_TX_BUFFER_LEN || tx_count == ROBOT_TX_QUEUE_LEN)
    {
        if (pose != 0U) robot_com_para.tx_drop_count++;
        else robot_com_para.tx_control_drop_count++;
        return 0U;
    }
    memcpy(tx_queue[tx_head].data, data, length);
    tx_queue[tx_head].data[length] = 0U;
    tx_queue[tx_head].length = length;
    tx_queue[tx_head].pose = pose;
    tx_head = (uint8_t)((tx_head + 1U) % ROBOT_TX_QUEUE_LEN);
    ++tx_count;
    robot_com_para.tx_queue_depth = tx_count;
    if (tx_count > robot_com_para.tx_queue_peak) robot_com_para.tx_queue_peak = tx_count;
    return 1U;
}

static void tx_service(void)
{
    uint32_t now = HAL_GetTick();
    HAL_StatusTypeDef result;
    if (tx_active != 0U && tx_done != 0U)
    {
        tx_active = 0U;
        tx_done = 0U;
        robot_com_para.tx_completed_count++;
        if (tx_queue[tx_tail].pose != 0U) robot_com_para.tx_pose_completed_count++;
        tx_pop();
    }
    if (tx_recover_pending == 0U &&
        ((tx_active != 0U && (uint32_t)(now - tx_started_tick) >= OPS9_TX_TIMEOUT_MS) ||
         (tx_retry_wait != 0U && (uint32_t)(now - tx_retry_tick) >= OPS9_TX_TIMEOUT_MS)))
    {
        tx_recover_pending = 1U;
        robot_com_para.tx_timeout_count++;
    }
    if (tx_recover_pending != 0U)
    {
        if (HAL_UART_AbortTransmit(&huart2) != HAL_OK) return;
        if (tx_active != 0U)
        {
            if (tx_queue[tx_tail].pose != 0U) robot_com_para.tx_drop_count++;
            else robot_com_para.tx_control_drop_count++;
            tx_pop();
        }
        tx_active = 0U;
        tx_done = 0U;
        tx_retry_wait = 0U;
        tx_recover_pending = 0U;
    }
    if (tx_active != 0U || tx_count == 0U) return;
    if (huart2.gState != HAL_UART_STATE_READY) result = HAL_BUSY;
    else
    {
        tx_done = 0U;
        tx_active = 1U;
        tx_started_tick = now;
        result = HAL_UART_Transmit_DMA(&huart2, tx_queue[tx_tail].data, tx_queue[tx_tail].length);
        if (result == HAL_OK) { tx_retry_wait = 0U; return; }
        tx_active = 0U;
    }
    if (result == HAL_BUSY)
    {
        robot_com_para.tx_busy_count++;
        if (tx_retry_wait == 0U) { tx_retry_wait = 1U; tx_retry_tick = now; }
        return; /* Retry without modifying or discarding the queued frame. */
    }
    robot_com_para.tx_error_count++;
    if (tx_queue[tx_tail].pose != 0U) robot_com_para.tx_drop_count++;
    else robot_com_para.tx_control_drop_count++;
    tx_pop();
    tx_retry_wait = 0U;
}

void Robot_com_tx_complete_callback(void)
{
    if (tx_active != 0U) tx_done = 1U;
}

void Robot_com_init(void)
{
    memset(&robot_com_para, 0, sizeof(robot_com_para));
    receive_state = command_head = command_tail = recover_pending = 0U;
    text_length = text_overflow = 0U;
    tx_head = tx_tail = tx_count = tx_active = tx_done = tx_retry_wait = tx_recover_pending = 0U;
    streaming = 0U;
    diagnostic_pending = 0U;
    last_send_tick = HAL_GetTick();
    robot_com_para.robot_com_control_point = get_control_para_point();
    robot_com_para.Robot_TX_data.header = 0x5CU;
    if (HAL_UART_Receive_IT(&huart2, &robot_com_receive_buffer, 1U) != HAL_OK) recover_pending = 1U;
}

void Robot_com_set_streaming(uint8_t enabled)
{
    uint8_t i;
    uint8_t skip;
    streaming = enabled != 0U ? 1U : 0U;
    last_send_tick = HAL_GetTick();
    if (streaming != 0U) return;
    /* Never cut a DMA-owned frame in half. Cancel only frames not yet started. */
    skip = tx_active != 0U ? 1U : 0U;
    for (i = skip; i < tx_count; ++i)
        if (tx_queue[(tx_tail + i) % ROBOT_TX_QUEUE_LEN].pose != 0U) robot_com_para.tx_cancel_count++;
    tx_count = skip;
    tx_head = (uint8_t)((tx_tail + skip) % ROBOT_TX_QUEUE_LEN);
    robot_com_para.tx_queue_depth = tx_count;
    if (tx_active == 0U) tx_retry_wait = 0U;
}

void Robot_com_reply(const char *message)
{
#if OPS9_TX_ASCII
    size_t length = strlen(message);
    if (length < ROBOT_TX_BUFFER_LEN) (void)tx_enqueue((const uint8_t *)message, (uint16_t)length, 0U);
    else robot_com_para.tx_control_drop_count++;
#else
    (void)message; /* Preserve a pure 14-byte stream for legacy binary receivers. */
#endif
}

void Robot_com_report_status(const char *state)
{
#if OPS9_TX_ASCII
    char response[ROBOT_TX_BUFFER_LEN];
    IMU_para_t imu;
    int length;
    IMU_get_snapshot(&imu);
    length = snprintf(response, sizeof(response),
        "STATE=%s,N=%lu,TX=%lu,DROP=%lu,CANCEL=%lu,ERR=%lu,RXOV=%lu,Q=%u,IMU=%u,HW_CAL=%u\r\n",
        state, (unsigned long)robot_com_para.tx_sample_count,
        (unsigned long)robot_com_para.tx_pose_completed_count,
        (unsigned long)robot_com_para.tx_drop_count, (unsigned long)robot_com_para.tx_cancel_count,
        (unsigned long)(robot_com_para.tx_error_count + robot_com_para.tx_timeout_count),
        (unsigned long)robot_com_para.rx_overflow_count, (unsigned)tx_count,
        (unsigned)imu.frame_valid, (unsigned)imu.hw_cal_status);
    if (length > 0 && (size_t)length < sizeof(response)) Robot_com_reply(response);
    else robot_com_para.tx_control_drop_count++;
#else
    (void)state;
#endif
}

uint8_t Robot_com_send_data(void)
{
    const control_para_t *control = robot_com_para.robot_com_control_point;
    uint32_t now = HAL_GetTick();
    uint32_t periods;
    uint16_t tx_length;
    if (streaming == 0U || (uint32_t)(now - last_send_tick) < OPS9_TX_PERIOD_MS) return 0U;
    periods = (uint32_t)(now - last_send_tick) / OPS9_TX_PERIOD_MS;
#if OPS9_ENCODER_ENABLED
    /* A late bracket may finish just before the next nominal slot. Pace
     * catch-up from the last attempt instead of emitting adjacent slots. */
    last_send_tick = now;
#else
    last_send_tick += periods * OPS9_TX_PERIOD_MS;
#endif
    robot_com_para.tx_sample_count += periods;
    robot_com_para.tx_drop_count += periods - 1U;
    if (tx_count == ROBOT_TX_QUEUE_LEN) { robot_com_para.tx_drop_count++; return 0U; }
    robot_com_para.Robot_TX_data.x = control->chassis_pos.x;
    robot_com_para.Robot_TX_data.y = control->chassis_pos.y;
    robot_com_para.Robot_TX_data.z = control->chassis_pos.z;
#if OPS9_TX_ASCII
    tx_length = write_ascii_pose(control);
    if (tx_length == 0U)
    {
        robot_com_para.tx_format_error_count++;
        robot_com_para.tx_drop_count++;
        return 0U;
    }
#else
    robot_tx_data[0] = 0x5CU;
    write_float_le(robot_tx_data + 1, control->chassis_pos.x);
    write_float_le(robot_tx_data + 5, control->chassis_pos.y);
    write_float_le(robot_tx_data + 9, control->chassis_pos.z);
    append_CRC8_check_sum(robot_tx_data, ROBOT_TX_DATA_LEN);
    robot_com_para.Robot_TX_data.check_sum = robot_tx_data[13];
    tx_length = ROBOT_TX_DATA_LEN;
#endif
    if (tx_enqueue(robot_tx_data, tx_length, 1U) == 0U) return 0U;
    tx_service();
    return 1U;
}

void Robot_com_send_imu_diagnostic(void)
{
#if OPS9_TX_ASCII
    uint16_t length;
    if (streaming == 0U || tx_count >= ROBOT_TX_QUEUE_LEN) return;
    length = write_ascii_imu();
    if (length != 0U) (void)tx_enqueue(robot_tx_data, length, 0U);
    tx_service();
#endif
}

static void command_enqueue(uint8_t command)
{
    uint8_t next = (uint8_t)((command_head + 1U) % ROBOT_COMMAND_QUEUE_LEN);
    robot_com_para.Robot_RX_data.header = ROBOT_CMD_HEADER;
    robot_com_para.Robot_RX_data.data = command;
    robot_com_para.last_command_tick = HAL_GetTick();
    if (next != command_tail) { command_queue[command_head] = command; command_head = next; }
    else robot_com_para.rx_overflow_count++;
}

void Robot_com_call_back(void)
{
    uint8_t byte = robot_com_receive_buffer;
    uint32_t now = HAL_GetTick();
    if (recover_pending != 0U) return;
    if (receive_state != 0U && (uint32_t)(now - header_tick) > OPS9_COMMAND_TIMEOUT_MS) receive_state = 0U;
    if ((text_length != 0U || text_overflow != 0U) &&
        (uint32_t)(now - text_tick) > OPS9_TEXT_COMMAND_TIMEOUT_MS) text_length = text_overflow = 0U;
    if (byte == ROBOT_CMD_HEADER)
    {
        receive_state = 1U;
        header_tick = now;
        text_length = text_overflow = 0U;
    }
    else if (receive_state != 0U)
    {
        receive_state = 0U;
        if (byte == ROBOT_CMD_START || byte == ROBOT_CMD_STOP || byte == ROBOT_CMD_STATUS ||
            byte == ROBOT_CMD_IMU_CAL || byte == ROBOT_CMD_IMU_CAL_CANCEL ||
            byte == 0x22U || (byte >= 0x30U && byte <= 0x33U)) command_enqueue(byte);
        else robot_com_para.rx_error_count++;
    }
    else if (byte == '\r' || byte == '\n')
    {
        text_command[text_length] = '\0';
        if (text_overflow != 0U) robot_com_para.rx_error_count++;
        else if (text_length != 0U)
        {
            if (strcmp(text_command, "START") == 0) command_enqueue(ROBOT_CMD_START);
            else if (strcmp(text_command, "STOP") == 0) command_enqueue(ROBOT_CMD_STOP);
            else if (strcmp(text_command, "STATUS") == 0) command_enqueue(ROBOT_CMD_STATUS);
            else if (strcmp(text_command, "IMUCAL") == 0) command_enqueue(ROBOT_CMD_IMU_CAL);
            else if (strcmp(text_command, "IMUCANCEL") == 0) command_enqueue(ROBOT_CMD_IMU_CAL_CANCEL);
            else robot_com_para.rx_error_count++;
        }
        text_length = text_overflow = 0U;
    }
    else if (byte >= 32U && byte <= 126U)
    {
        text_tick = now;
        if (byte >= 'a' && byte <= 'z') byte = (uint8_t)(byte - 'a' + 'A');
        if (text_length < sizeof(text_command) - 1U && text_overflow == 0U) text_command[text_length++] = (char)byte;
        else text_overflow = 1U;
    }
    else { text_length = 0U; text_overflow = 1U; text_tick = now; }
    if (HAL_UART_Receive_IT(&huart2, &robot_com_receive_buffer, 1U) != HAL_OK) recover_pending = 1U;
}

void Robot_com_check_task(void)
{
    if (recover_pending != 0U && HAL_UART_AbortReceive(&huart2) == HAL_OK)
    {
        uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        receive_state = text_length = text_overflow = 0U;
        recover_pending = 0U;
        if (HAL_UART_Receive_IT(&huart2, &robot_com_receive_buffer, 1U) != HAL_OK) recover_pending = 1U;
        __set_PRIMASK(irq_state);
    }
    tx_service();
}

void Robot_com_uart_error_recover(void)
{
    recover_pending = 1U;
    robot_com_para.rx_error_count++;
    /* RX overrun/parity errors do not invalidate an independent TX DMA. */
    if ((huart2.ErrorCode & HAL_UART_ERROR_DMA) != 0U && tx_active != 0U)
    { tx_recover_pending = 1U; robot_com_para.tx_error_count++; }
}

uint8_t Robot_com_take_command(uint8_t *command)
{
    uint32_t irq_state;
    uint8_t available = 0U;
    if (command == NULL) return 0U;
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (command_tail != command_head)
    {
        *command = command_queue[command_tail];
        command_tail = (uint8_t)((command_tail + 1U) % ROBOT_COMMAND_QUEUE_LEN);
        available = 1U;
    }
    __set_PRIMASK(irq_state);
    return available;
}

uint8_t get_ops_cmd_data(void) { return robot_com_para.Robot_RX_data.data; }
const robot_com_para_t *get_robot_com_para_point(void) { return &robot_com_para; }
