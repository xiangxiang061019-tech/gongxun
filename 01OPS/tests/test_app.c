/* Executes the actual application sources, replacing only MCU/HAL operations. */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <limits.h>
#include "stm32f1xx_hal.h"

int mock_usart1, mock_usart2;
GPIO_TypeDef mock_gpioa;
static TIM_TypeDef mock_tim1, mock_tim2;
TIM_HandleTypeDef htim1 = {&mock_tim1}, htim2 = {&mock_tim2};
UART_HandleTypeDef huart1 = {USART1, 0U, 0U}, huart2 = {USART2, 0U, 0U};
static uint32_t clock_ms, irq_mask;
static uint32_t dma_starts, irq_rx_starts, tx_starts, aborts, timer_starts;
static uint8_t *dma_buffer, *command_buffer, *inflight_tx;
static uint16_t dma_size, physical_dma_position, inflight_size;
static GPIO_PinState wheel_direction[2] = {GPIO_PIN_SET, GPIO_PIN_SET};
static uint8_t config_commands[8][5];
static uint32_t config_command_count;
static uint8_t yaw_reset_requested;
static HAL_StatusTypeDef dma_result = HAL_OK, command_result = HAL_OK, config_result = HAL_OK;
static unsigned assertions;
static uint32_t reset_calls;
static HAL_StatusTypeDef uart_tx_result = HAL_OK;
static char last_reply[192];
#define CHECK(condition) do { ++assertions; if (!(condition)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #condition); exit(1); } } while (0)
#define CLOSE(a, b) CHECK(fabsf((a) - (b)) < 0.0001f)

/* One translation unit exposes private parser state for boundary validation. */
#include "imu.c"
#include "encoder.c"
#include "ops9_control.c"
#include "robot_com.c"
#include "crc8_crc16.c"
#include "../examples/ops9_ascii_receiver.c"

uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1U; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
uint32_t HAL_GetTick(void) { return clock_ms; }
void HAL_Delay(uint32_t ms) { clock_ms += ms; }
void Error_Handler(void) { CHECK(0); }
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *timer)
{
    CHECK(timer == &htim1 || timer == &htim2);
    ++timer_starts;
    return HAL_OK;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    CHECK(port == GPIOA);
    return wheel_direction[pin == GPIO_PIN_10 ? 0 : 1];
}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    CHECK(uart == &huart1);
    ++dma_starts;
    dma_buffer = data;
    dma_size = size;
    physical_dma_position = 0U;
    return dma_result;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{
    CHECK(uart == &huart1 || uart == &huart2);
    ++aborts;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size, uint32_t timeout)
{
    CHECK(uart == &huart1 && size == 5U && timeout <= 100U);
    if (config_command_count < 8U) memcpy(config_commands[config_command_count], data, 5U);
    ++config_command_count;
    if (config_result == HAL_OK && memcmp(data, "\xFF\xAA\x76\x00\x00", 5U) == 0)
        yaw_reset_requested = 1U;
    return config_result;
}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    CHECK(uart == &huart2 && size == 1U);
    ++irq_rx_starts;
    command_buffer = data;
    return command_result;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size)
{
    CHECK(uart == &huart2);
#if OPS9_TX_ASCII
    CHECK(size > 0U && size < ROBOT_TX_BUFFER_LEN);
#else
    CHECK(size == 14U);
#endif
    CHECK(uart->gState == HAL_UART_STATE_READY);
    if (uart_tx_result != HAL_OK) return uart_tx_result;
    uart->gState = HAL_UART_STATE_BUSY_TX;
    inflight_tx = data;
    inflight_size = size;
    ++tx_starts;
    return HAL_OK;
}

void NVIC_SystemReset(void) { ++reset_calls; }
HAL_StatusTypeDef HAL_TIM_Base_Stop(TIM_HandleTypeDef *timer)
{
    CHECK(timer == &htim1 || timer == &htim2);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *uart)
{
    CHECK(uart == &huart2);
    uart->gState = HAL_UART_STATE_READY;
    return HAL_OK;
}
static void finish_tx(void)
{
    unsigned guard = 0U;
    while (tx_active != 0U || tx_count != 0U)
    {
        CHECK(++guard < 32U);
        if (tx_active != 0U)
        {
            if (tx_queue[tx_tail].pose == 0U)
            {
                memcpy(last_reply, inflight_tx, inflight_size);
                last_reply[inflight_size] = '\0';
            }
            huart2.gState = HAL_UART_STATE_READY;
            Robot_com_tx_complete_callback();
        }
        Robot_com_check_task();
    }
}
static void robot_test_start(void)
{
    uart_tx_result = HAL_OK;
    finish_tx();
    huart2.gState = HAL_UART_STATE_READY;
    Robot_com_init();
    Robot_com_set_streaming(1U);
}

static void frame_make(uint8_t frame[11], uint8_t type, int16_t value)
{
    unsigned i;
    uint16_t raw = (uint16_t)value;
    memset(frame, 0, 11U);
    frame[0] = 0x55U;
    frame[1] = type;
    frame[6] = (uint8_t)raw;
    frame[7] = (uint8_t)(raw >> 8);
    for (i = 0; i < 10U; ++i) frame[10] = (uint8_t)(frame[10] + frame[i]);
}
static void dma_feed(const uint8_t *data, size_t size)
{
    size_t i;
    for (i = 0; i < size; ++i)
    {
        dma_buffer[physical_dma_position++] = data[i];
        if (physical_dma_position == dma_size / 2U)
            HAL_UARTEx_RxEventCallback(&huart1, physical_dma_position);
        if (physical_dma_position == dma_size)
        {
            HAL_UARTEx_RxEventCallback(&huart1, dma_size);
            physical_dma_position = 0U;
        }
    }
    /* IDLE may repeat the same position as HT/TC; it must not duplicate bytes. */
    HAL_UARTEx_RxEventCallback(&huart1, physical_dma_position == 0U ? dma_size : physical_dma_position);
}
static void imu_reset(void)
{
    clock_ms = 0U;
    config_command_count = 0U;
    yaw_reset_requested = 0U;
    config_result = HAL_OK;
    dma_result = HAL_OK;
    irq_mask = 0U;
    IMU_init();
    CHECK(clock_ms == 0U && config_command_count == 0U);
    CHECK(imu_para.hw_cal_status == IMU_HW_CAL_IDLE);
}
static void yaw_feed(int16_t raw)
{
    uint8_t frame[11];
    frame_make(frame, 0x53U, raw);
    dma_feed(frame, 11U);
    IMU_check_task();
}

static void boot_zero_complete_for_test(void)
{
    /* The first valid angle arms the command; a later fresh zero angle is the
     * acknowledgement. This mirrors the HWT101 power-on 0x76 exchange. */
    yaw_feed(1234);
    clock_ms += OPS9_IMU_BOOT_ZERO_RETRY_MS;
    IMU_check_task();
    CHECK(yaw_reset_requested != 0U);
    yaw_reset_requested = 0U;
    yaw_feed(0);
    CHECK(IMU_boot_zero_done() != 0U && IMU_boot_zero_pending() == 0U);
}
static void gyro_feed(int16_t raw, int16_t temperature_centi_c)
{
    uint8_t frame[11];
    unsigned i;
    frame_make(frame, 0x52U, raw);
    frame[8] = (uint8_t)(uint16_t)temperature_centi_c;
    frame[9] = (uint8_t)((uint16_t)temperature_centi_c >> 8);
    frame[10] = 0U;
    for (i = 0U; i < 10U; ++i) frame[10] = (uint8_t)(frame[10] + frame[i]);
    dma_feed(frame, sizeof(frame));
}
static void command_feed(uint8_t byte)
{
    *command_buffer = byte;
    Robot_com_call_back();
}
static uint8_t crc8_reference(const uint8_t *data, size_t size)
{
    uint8_t crc = 0xFFU;
    size_t i;
    unsigned bit;
    for (i = 0; i < size; ++i)
    {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; ++bit)
            crc = (uint8_t)((crc >> 1U) ^ ((crc & 1U) ? 0x8CU : 0U));
    }
    return crc;
}

static void check_transmitted_pose(float x_m, float y_m, float yaw_rad)
{
#if OPS9_TX_ASCII
    ops9_ascii_receiver_t receiver;
    ops9_ascii_pose_t pose = {0.0f, 0.0f, 0.0f};
    uint16_t i;
    unsigned complete = 0U;
    const char *checksum;
    ops9_ascii_receiver_init(&receiver);
    CHECK(inflight_size > 8U && inflight_size <= 65U);
    CHECK(inflight_tx[inflight_size - 2U] == '\r' && inflight_tx[inflight_size - 1U] == '\n');
    for (i = 0U; i < inflight_size; ++i)
    {
        int result = ops9_ascii_receive_byte(&receiver, inflight_tx[i], &pose);
        CHECK(result >= 0);
        if (result == 1) ++complete;
    }
    CHECK(complete == 1U);
    CHECK(fabsf(pose.x_mm - x_m * 1000.0f) < 0.0501f);
    CHECK(fabsf(pose.y_mm - y_m * 1000.0f) < 0.0501f);
    CHECK(fabsf(pose.yaw_deg - yaw_rad * (180.0f / OPS9_PI)) < 0.0501f);
    checksum = strstr((const char *)inflight_tx, ",C=");
    CHECK(checksum != NULL);
    CHECK((unsigned)atoi(checksum + 3) == crc8_reference(inflight_tx, (size_t)(checksum - (const char *)inflight_tx)));
#else
    float decoded[3];
    CHECK(inflight_size == 14U && inflight_tx[0] == 0x5CU);
    CHECK(inflight_tx[13] == crc8_reference(inflight_tx, 13U));
    memcpy(&decoded[0], inflight_tx + 1, 4U);
    memcpy(&decoded[1], inflight_tx + 5, 4U);
    memcpy(&decoded[2], inflight_tx + 9, 4U);
    CHECK(decoded[0] == x_m && decoded[1] == y_m && decoded[2] == yaw_rad);
#endif
}

#if OPS9_TX_ASCII
static unsigned feed_ascii_test(ops9_ascii_receiver_t *receiver, const uint8_t *data,
                               size_t size, ops9_ascii_pose_t *pose)
{
    unsigned complete = 0U;
    size_t i;
    for (i = 0U; i < size; ++i)
        if (ops9_ascii_receive_byte(receiver, data[i], pose) == 1) ++complete;
    return complete;
}

static void test_ascii_protocol(void)
{
    uint8_t saved[ROBOT_TX_BUFFER_LEN], corrupt[ROBOT_TX_BUFFER_LEN];
    uint16_t saved_size;
    uint32_t sends, format_errors;
    size_t i;
    unsigned bit;
    ops9_ascii_receiver_t receiver;
    ops9_ascii_pose_t pose = {777.0f, 888.0f, 999.0f, 0U, 0U};
    const char *malformed[] = {
        "X=nan,Y=0.000,A=0.000", "X=1.00,Y=0.000,A=0.000",
        "X=1.0000,Y=0.000,A=0.000", "X=+1.000,Y=0.000,A=0.000",
        "X=2147483.648,Y=0.000,A=0.000", "X=1.000,A=0.000,Y=0.000",
        "X=,Y=0.000,A=0.000", "X=214748364.8,Y=0.0,A=0.0",
        "X=-214748364.8,Y=0.0,A=0.0", "X=-2147483.648,Y=0.000,A=0.000",
        "X=1e3,Y=0.0,A=0.0", "X=1.,Y=0.0,A=0.0"
    };
    finish_tx();
    huart2.gState = HAL_UART_STATE_READY;
    robot_test_start();
    control_para.chassis_pos.x = 1.234567f;
    control_para.chassis_pos.y = -0.0000004f;
    control_para.chassis_pos.z = -OPS9_PI / 2.0f;
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    CHECK(strncmp((char *)inflight_tx, "X=1234.6,Y=0.0,A=-90.0,N=", sizeof("X=1234.6,Y=0.0,A=-90.0,N=") - 1U) == 0);
    check_transmitted_pose(1.234567f, -0.0000004f, -OPS9_PI / 2.0f);
    saved_size = inflight_size;
    memcpy(saved, inflight_tx, saved_size);
    /* Resume at every possible UART chunk split. */
    for (i = 0U; i < saved_size; ++i)
    {
        ops9_ascii_receiver_init(&receiver);
        CHECK(feed_ascii_test(&receiver, saved, i, &pose) == 0U);
        CHECK(feed_ascii_test(&receiver, saved + i, saved_size - i, &pose) == 1U);
    }
    ops9_ascii_receiver_init(&receiver);
    CHECK(feed_ascii_test(&receiver, (const uint8_t *)"noise\r\n", 7U, &pose) == 0U);
    CHECK(feed_ascii_test(&receiver, saved, 9U, &pose) == 0U);
    CHECK(feed_ascii_test(&receiver, saved, saved_size, &pose) == 1U);
    CHECK(feed_ascii_test(&receiver, saved, saved_size, &pose) == 1U);
    /* Every single-bit change must be rejected and preserve the last pose. */
    for (i = 0U; i < saved_size; ++i)
    {
        for (bit = 0U; bit < 8U; ++bit)
        {
            memcpy(corrupt, saved, saved_size);
            corrupt[i] ^= (uint8_t)(1U << bit);
            pose.x_mm = 777.0f;
            ops9_ascii_receiver_init(&receiver);
            CHECK(feed_ascii_test(&receiver, corrupt, saved_size, &pose) == 0U);
            CHECK(pose.x_mm == 777.0f);
        }
    }
    for (i = 0U; i < sizeof(malformed) / sizeof(malformed[0]); ++i)
    {
        char line[64];
        int length = snprintf(line, sizeof(line), "%s,C=%03u\r\n", malformed[i],
            (unsigned)crc8_reference((const uint8_t *)malformed[i], strlen(malformed[i])));
        CHECK(length > 0 && (size_t)length < sizeof(line));
        ops9_ascii_receiver_init(&receiver);
        CHECK(feed_ascii_test(&receiver, (const uint8_t *)line, (size_t)length, &pose) == 0U);
    }
    /* Legacy three-decimal payloads retain their physical units and CRC. */
    {
        const char *payloads[] = {
            "X=12.345,Y=-4.567,A=2.890,N=9",
            "X=2147483.647,Y=-2147483.647,A=0.000,N=10",
            "X=214748364.7,Y=-214748364.7,A=0.0,N=11"
        };
        for (i = 0U; i < sizeof(payloads) / sizeof(payloads[0]); ++i)
        {
            char line[96];
            int length = snprintf(line, sizeof(line), "%s,C=%03u\r\n", payloads[i],
                (unsigned)crc8_reference((const uint8_t *)payloads[i], strlen(payloads[i])));
            CHECK(length > 0 && (size_t)length < sizeof(line));
            ops9_ascii_receiver_init(&receiver);
            CHECK(feed_ascii_test(&receiver, (const uint8_t *)line, (size_t)length, &pose) == 1U);
            if (i == 0U)
            {
                CLOSE(pose.x_mm, 12.345f); CLOSE(pose.y_mm, -4.567f);
                CLOSE(pose.yaw_deg, 2.890f);
                CHECK(pose.sequence == 9U);
            }
        }
    }
    ops9_ascii_receiver_init(&receiver);
    CHECK(ops9_ascii_receive_byte(&receiver, 'X', &pose) == 0);
    for (i = 0U; i < 100U; ++i) CHECK(ops9_ascii_receive_byte(&receiver, '9', &pose) != 1);
    CHECK(feed_ascii_test(&receiver, saved, saved_size, &pose) == 1U);
    CHECK(ops9_ascii_receive_byte(NULL, 0U, &pose) == -1);
    CHECK(ops9_ascii_receive_byte(&receiver, 0U, NULL) == -1);
    /* The longest supported signed fields still fit one 10 ms TX period. */
    finish_tx();
    huart2.gState = HAL_UART_STATE_READY;
    control_para.chassis_pos.x = -214700.0f;
    control_para.chassis_pos.y = -214700.0f;
    control_para.chassis_pos.z = -214700000.0f * (OPS9_PI / 180.0f);
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    CHECK(inflight_size >= 56U && inflight_size <= 65U);
    ops9_ascii_receiver_init(&receiver);
    CHECK(feed_ascii_test(&receiver, inflight_tx, inflight_size, &pose) == 1U);
    sends = tx_starts;
    format_errors = robot_com_para.tx_format_error_count;
    finish_tx();
    huart2.gState = HAL_UART_STATE_READY;
    control_para.chassis_pos.x = NAN;
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    control_para.chassis_pos.x = INFINITY;
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    control_para.chassis_pos.x = 300000.0f;
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    CHECK(tx_starts == sends);
    CHECK(robot_com_para.tx_format_error_count == format_errors + 3U);
    control_para.chassis_pos.x = control_para.chassis_pos.y = control_para.chassis_pos.z = 0.0f;
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    check_transmitted_pose(0.0f, 0.0f, 0.0f);
    puts("PASS ASCII: units/rounding, fragmentation, resync, corruption/overflow rejection, bounds, NaN/Inf, recovery");
}

static void test_ascii_imu_diagnostic(void)
{
    const char *checksum;
    double gz, bias, temperature, covariance;
    unsigned long sequence;
    unsigned crc;
    uint32_t sends;
    robot_test_start();
    imu_para.gyro_z_dps = 0.14f;
    imu_para.gyro_z_bias_dps = -0.06f;
    imu_para.temperature_c = 25.04f;
    imu_para.yaw_variance = 0.024f;
    robot_com_para.tx_sample_count = 42U;
    Robot_com_send_imu_diagnostic();
    CHECK(tx_active != 0U);
    CHECK(strncmp((const char *)inflight_tx, "IMU,GZ=0.1,B=-0.1,T=25.0,K=0.0,N=42,C=",
        sizeof("IMU,GZ=0.1,B=-0.1,T=25.0,K=0.0,N=42,C=") - 1U) == 0);
    CHECK(sscanf_s((const char *)inflight_tx, "IMU,GZ=%lf,B=%lf,T=%lf,K=%lf,N=%lu,C=%u",
        &gz, &bias, &temperature, &covariance, &sequence, &crc) == 6);
    CHECK(fabs(gz - 0.1) < 0.0001 && fabs(bias + 0.1) < 0.0001);
    CHECK(temperature == 25.0 && covariance == 0.0 && sequence == 42UL);
    checksum = strstr((const char *)inflight_tx, ",C=");
    CHECK(checksum != NULL);
    CHECK(crc == crc8_reference(inflight_tx, (size_t)(checksum - (const char *)inflight_tx)));
    CHECK(inflight_tx[inflight_size - 2U] == '\r' && inflight_tx[inflight_size - 1U] == '\n');
    finish_tx(); sends = tx_starts;
    imu_para.gyro_z_dps = NAN;
    Robot_com_send_imu_diagnostic();
    CHECK(tx_starts == sends);
    puts("PASS IMU ASCII: one decimal in physical units, bias rounding, covariance, sequence, CRC and non-finite rejection");
}
#endif

static void test_imu_frames(void)
{
    uint8_t frame[11], noise[3] = {0x91U, 0x00U, 0xEEU};
    IMU_para_t state;
    uint32_t count, starts;
    unsigned i;
    imu_reset();
    starts = dma_starts;
    CHECK(config_command_count == 0U && imu_para.get_data_flag == 0U);
    dma_feed(noise, sizeof(noise));
    frame_make(frame, 0x53U, 16384);
    dma_feed(frame, 2U);
    CHECK(imu_para.frame_count == 0U);
    dma_feed(frame + 2, 4U);
    CHECK(imu_para.frame_count == 0U);
    dma_feed(frame + 6, 5U);
    CLOSE(imu_para.yaw, OPS9_PI / 2.0f);
    CHECK(imu_para.frame_count == 1U);
    yaw_feed(-16384);
    CLOSE(imu_para.yaw, -OPS9_PI / 2.0f);
    yaw_feed(INT16_MIN);
    CLOSE(imu_para.yaw, -OPS9_PI);
    count = imu_para.frame_count;
    frame_make(frame, 0x52U, 1000);
    dma_feed(frame, 11U);
    frame_make(frame, 0x5FU, 1234);
    dma_feed(frame, 11U);
    CHECK(imu_para.frame_count == count);
    frame_make(frame, 0x53U, 2000);
    frame[10] ^= 1U;
    dma_feed(frame, 11U);
    CHECK(imu_para.frame_count == count);
    CHECK(imu_para.frame_error_count > 0U);
    /* Half a frame followed by a fresh header must resynchronize. */
    frame_make(frame, 0x53U, 3000);
    dma_feed(frame, 5U);
    yaw_feed(0);
    CHECK(imu_para.frame_count == count + 1U);
    CLOSE(imu_para.yaw, 0.0f);
    count = imu_para.frame_count;
    for (i = 0U; i < 1000U; ++i)
    {
        int16_t raw = (int16_t)((int)(i % 600U) - 300);
        size_t split = (i % 10U) + 1U;
        frame_make(frame, 0x53U, raw);
        dma_feed(frame, split);
        dma_feed(frame + split, 11U - split);
        CHECK(imu_para.frame_count == count + i + 1U);
        CLOSE(imu_para.raw_yaw, (float)raw * OPS9_PI / 32768.0f);
        CHECK(imu_frame_length < IMU_FRAME_LEN);
    }
    CHECK(dma_starts == starts); /* No normal-operation abort/restart gaps. */
    HAL_UARTEx_RxEventCallback(&huart1, 0U);
    HAL_UARTEx_RxEventCallback(&huart1, OPS9_IMU_DMA_SIZE + 1U);
    CHECK(imu_para.frame_count == count + 1000U);
    irq_mask = 1U;
    IMU_get_snapshot(&state);
    CHECK(irq_mask == 1U && state.frame_count == imu_para.frame_count);
    irq_mask = 0U;
    puts("PASS IMU: signed yaw, splits, resync, checksum, ignored types, DMA wraps/duplicate events (1000 frames)");
}

static void test_imu_filter(void)
{
    float variance, wrapped_delta, expected_bias, baseline_yaw;
    unsigned i;
    imu_reset();
    boot_zero_complete_for_test();
    gyro_feed(0, 2500);
    CLOSE(imu_para.temperature_c, 25.0f);
    yaw_feed(0);
    variance = imu_para.yaw_variance;
    CHECK(variance > 0.0f);
    clock_ms += 10U;
    gyro_feed(0, 2500);
    yaw_feed(1000);
    CLOSE(imu_para.raw_yaw, 1000.0f * OPS9_PI / 32768.0f);
    CHECK(imu_para.yaw > 0.0f && imu_para.yaw < imu_para.raw_yaw);
    CHECK(imu_para.yaw_variance > 0.0f && imu_para.yaw_variance < variance);

    /* A small, real turn must not silently become a learned static bias. */
    for (i = 0U; i < 250U; ++i)
    {
        clock_ms += 10U;
        gyro_feed(16, 3500); /* About one degree/s, below the old static threshold. */
    }
    expected_bias = OPS9_IMU_GYRO_BIAS_DPS +
        OPS9_IMU_GYRO_TEMP_SLOPE_DPS_PER_C * (35.0f - OPS9_IMU_GYRO_TEMP_REF_C);
    CLOSE(imu_para.gyro_z_bias_dps, expected_bias);
    CLOSE(imu_para.temperature_c, 35.0f);

    /* Temperature correction must affect the predictor, not just telemetry. */
    imu_reset(); boot_zero_complete_for_test(); gyro_feed(0, 2500); yaw_feed(0);
    clock_ms += 100U; gyro_feed(0, 2500); yaw_feed(0);
    baseline_yaw = imu_para.yaw;
    imu_reset(); boot_zero_complete_for_test(); gyro_feed(0, 3500); yaw_feed(0);
    clock_ms += 100U; gyro_feed(0, 3500); yaw_feed(0);
    if (OPS9_IMU_GYRO_TEMP_SLOPE_DPS_PER_C > 0.0f)
        CHECK(imu_para.yaw < baseline_yaw);
    else
        CLOSE(imu_para.yaw, baseline_yaw);

    /* Angle-only operation and a lost gyro stream retain the raw heading. */
    clock_ms += OPS9_IMU_TIMEOUT_MS + 1U;
    yaw_feed(2345);
    CLOSE(imu_para.yaw, imu_para.raw_yaw);
    CHECK(imu_para.yaw_variance == 0.0f);
    clock_ms += 10U; gyro_feed(0, 2500); yaw_feed(-2345);
    CLOSE(imu_para.yaw, imu_para.raw_yaw); /* Re-seed after the gap. */
    CHECK(imu_para.yaw_variance > 0.0f);

    imu_reset(); boot_zero_complete_for_test(); gyro_feed(328, 2500); yaw_feed(32586);
    baseline_yaw = imu_para.yaw;
    clock_ms += 100U; gyro_feed(328, 2500); yaw_feed(-32586);
    wrapped_delta = imu_wrap_pi(imu_para.yaw - baseline_yaw);
    CHECK(wrapped_delta > 0.0f && wrapped_delta < 0.1f);
    CHECK(fabsf(imu_wrap_pi(imu_para.yaw - imu_para.raw_yaw)) < 0.01f);

    /* Same-tick DMA angle frames must not fabricate prediction time. */
    imu_reset(); boot_zero_complete_for_test(); gyro_feed(1638, 2500); yaw_feed(0);
    yaw_feed(0);
    CLOSE(imu_para.yaw, 0.0f);
    puts("PASS IMU filter: live Kalman smoothing, wrapped innovation, stale-rate fallback, measured temperature correction, no slow-turn bias learning");
}

static void test_imu_recovery(void)
{
    uint32_t old_aborts, old_starts;
    imu_reset();
    boot_zero_complete_for_test();
    old_aborts = aborts;
    old_starts = dma_starts;
    clock_ms += OPS9_IMU_TIMEOUT_MS + 1U;
    IMU_check_task();
    CHECK(imu_para.frame_valid == 0U);
    CHECK(aborts == old_aborts && dma_starts == old_starts);
    yaw_feed(100);
    CHECK(imu_para.frame_valid == 1U);
    IMU_uart_error_recover();
    CHECK(imu_para.frame_valid == 0U && aborts == old_aborts);
    IMU_check_task();
    CHECK(aborts == old_aborts + 1U && dma_starts == old_starts + 1U);
    yaw_feed(-100);
    CHECK(imu_para.frame_valid == 1U);
    clock_ms = UINT32_MAX - 50U;
    yaw_feed(0);
    clock_ms = 60U;
    IMU_check_task();
    CHECK(imu_para.frame_valid == 1U);
    imu_reset();
    boot_zero_complete_for_test();
    config_result = HAL_TIMEOUT;
    CHECK(IMU_hw_bias_calibration_start() != 0U);
    IMU_check_task();
    CHECK(imu_para.hw_cal_status == IMU_HW_CAL_TX_ERROR);
    config_result = HAL_OK;
    IMU_uart_error_recover();
    dma_result = HAL_BUSY;
    IMU_check_task();
    CHECK(imu_rx_active == 0U && imu_recover_pending == 1U);
    dma_result = HAL_OK;
    IMU_check_task();
    CHECK(imu_rx_active == 1U && imu_recover_pending == 0U);
    puts("PASS IMU: stale data, reconnection, UART error recovery, calibration TX failure, tick wrap");
}

static void test_boot_yaw_zero(void)
{
    imu_reset();
    CHECK(IMU_boot_zero_done() == 0U && IMU_boot_zero_pending() != 0U);
    yaw_feed(1234);
    CHECK(config_command_count == 0U);
    clock_ms += OPS9_IMU_BOOT_ZERO_RETRY_MS - 1U;
    IMU_check_task();
    CHECK(config_command_count == 0U);
    clock_ms += 1U;
    IMU_check_task();
    CHECK(config_command_count == 1U);
    CHECK(memcmp(config_commands[0], "\xFF\xAA\x76\x00\x00", 5U) == 0);
    CHECK(yaw_reset_requested != 0U);
    yaw_reset_requested = 0U;
    yaw_feed(0);
    CHECK(IMU_boot_zero_done() != 0U && IMU_boot_zero_pending() == 0U);
    CHECK(boot_zero_active == 0U && config_command_count == 1U);
    puts("PASS IMU boot: waits for angle data, sends 0x76=0 at 20 ms, stops at zero");
}

static void test_hw_bias_calibration(void)
{
    imu_reset();
    boot_zero_complete_for_test();
    config_command_count = 0U;
    gyro_feed(0, 2500);
    yaw_feed(1000);
    CHECK(kalman_initialized != 0U && gyro_received != 0U);
    CHECK(IMU_hw_bias_calibration_start() != 0U);
    IMU_check_task();
    CHECK(config_command_count == 1U);
    CHECK(memcmp(config_commands[0], "\xFF\xAA\x69\x88\xB5", 5U) == 0);
    clock_ms += OPS9_IMU_COMMAND_GAP_MS;
    IMU_check_task();
    CHECK(config_command_count == 2U && imu_para.hw_cal_status == IMU_HW_CAL_RUNNING);
    CHECK(memcmp(config_commands[1], "\xFF\xAA\x48\x01\x00", 5U) == 0);
    clock_ms += OPS9_IMU_HW_BIAS_CAL_MS - 1U;
    IMU_check_task();
    CHECK(config_command_count == 2U);
    clock_ms += 1U;
    IMU_check_task();
    IMU_check_task();
    CHECK(config_command_count == 3U && imu_para.hw_cal_status == IMU_HW_CAL_STOPPING);
    CHECK(memcmp(config_commands[2], "\xFF\xAA\x69\x88\xB5", 5U) == 0);
    clock_ms += OPS9_IMU_COMMAND_GAP_MS;
    IMU_check_task();
    CHECK(config_command_count == 4U && imu_para.hw_cal_status == IMU_HW_CAL_DONE);
    CHECK(kalman_initialized == 0U && gyro_received == 0U);
    gyro_feed(0, 2500);
    yaw_feed(-1000);
    CLOSE(imu_para.yaw, imu_para.raw_yaw);
    CHECK(memcmp(config_commands[3], "\xFF\xAA\x48\x00\x00", 5U) == 0);

    imu_reset();
    CHECK(IMU_hw_bias_calibration_start() == 0U); /* Boot zero owns startup. */
    boot_zero_complete_for_test();
    config_command_count = 0U;
    CHECK(IMU_hw_bias_calibration_start() != 0U);
    IMU_check_task();
    clock_ms += OPS9_IMU_COMMAND_GAP_MS;
    IMU_check_task();
    IMU_hw_bias_calibration_cancel();
    IMU_check_task();
    IMU_check_task();
    CHECK(config_command_count == 3U && imu_para.hw_cal_status == IMU_HW_CAL_STOPPING);
    clock_ms += OPS9_IMU_COMMAND_GAP_MS;
    IMU_check_task();
    CHECK(config_command_count == 4U && imu_para.hw_cal_status == IMU_HW_CAL_CANCELLED);
    CHECK(memcmp(config_commands[3], "\xFF\xAA\x48\x00\x00", 5U) == 0);
    puts("PASS IMU RKMODE: SDK unlock/start/20 s/unlock/stop bytes and cancellation");
}

static void begin_control(void)
{
    IMU_para_t imu;
    IMU_get_snapshot(&imu);
    CHECK(Control_start(&imu) != 0U);
}

#if OPS9_ENCODER_ENABLED
static void add_wheel_pulses(int32_t a, int32_t b)
{
    wheel_direction[0] = a < 0 ? GPIO_PIN_RESET : GPIO_PIN_SET;
    wheel_direction[1] = b < 0 ? GPIO_PIN_RESET : GPIO_PIN_SET;
    mock_tim1.CNT += (uint32_t)(a < 0 ? -a : a);
    mock_tim2.CNT += (uint32_t)(b < 0 ? -b : b);
}

static void odom_begin(int16_t raw_yaw)
{
    imu_reset();
    boot_zero_complete_for_test();
    yaw_feed(raw_yaw);
    begin_control();
}

static void odom_step(uint32_t ms, int32_t a, int32_t b, int16_t yaw, uint8_t direction)
{
    clock_ms += ms;
    add_wheel_pulses(a, b);
    yaw_feed(yaw);
    Control_task(direction);
    CHECK(control_para.pose_valid != 0U);
}

static void test_encoder_and_odometry(void)
{
    const float scale = 2.0f * OPS9_PI * OPS9_WHEEL_RADIUS_M / OPS9_ENCODER_PULSES;
    const float diagonal = 0.7071067811865475f;
    encoder_sample_t sample;
    uint32_t starts = timer_starts;
    unsigned direction;
    clock_ms = UINT32_MAX - 2U;
    mock_tim1.CNT = 65530U;
    mock_tim2.CNT = 200U;
    wheel_direction[0] = GPIO_PIN_SET;
    wheel_direction[1] = GPIO_PIN_RESET;
    CHECK(Encoder_init() == UINT32_MAX - 2U);
    CHECK(timer_starts == starts + 2U);
    mock_tim1.CNT = 4U;
    mock_tim2.CNT = 207U;
    CHECK(Encoder_task(&sample) == 0U);
    clock_ms += 5U;
    CHECK(Encoder_task(&sample) == 1U && sample.start_ms == UINT32_MAX - 2U && sample.end_ms == 2U);
    CHECK(sample.count[0] == 10 && sample.count[1] == -7);
    CHECK(mock_tim1.CNT == 4U && mock_tim2.CNT == 207U);
    CLOSE(encoder_para[0].rate, 10.0f * 2.0f * OPS9_PI / 1024.0f / 0.005f);
    mock_tim1.CNT = 40004U;
    clock_ms += 5U;
    CHECK(Encoder_task(&sample) == 1U && encoder_para[0].count == 40000);
    encoder_para[0].total_count = INT32_MAX;
    mock_tim1.CNT += 10U;
    clock_ms += 1U;
    CHECK(Encoder_task(&sample) == 1U && encoder_para[0].total_count == (int64_t)INT32_MAX + 10);
    CHECK(get_encoder_para_point(2U) == NULL);
    Encoder_stop();

    for (direction = 0; direction < 4U; ++direction)
    {
        float x = (direction == 0U ? 50.0f : direction == 1U ? 150.0f : direction == 2U ? -50.0f : -150.0f) * diagonal * scale;
        float y = (direction == 0U ? -150.0f : direction == 1U ? 50.0f : direction == 2U ? 150.0f : -50.0f) * diagonal * scale;
        odom_begin(0);
        odom_step(1U, 100, 50, 0, (uint8_t)direction);
        CLOSE(control_para.chassis_pos.x, x);
        CLOSE(control_para.chassis_pos.y, y);
        Control_stop();
    }
    /* At either quarter turn, forward must move along the corresponding world Y. */
    for (direction = 0U; direction < 2U; ++direction)
    {
        const int16_t angle = (int16_t)(direction == 0U ? 16384 : -16384);
        const float forward = 200.0f * diagonal * scale;
        const float expected_y = direction == 0U ? forward : -forward;
        odom_begin(angle);
        odom_step(1U, 100, -100, angle, 2U);
        CLOSE(control_para.chassis_line.x, forward);
        CLOSE(control_para.chassis_line.y, 0.0f);
        CLOSE(control_para.chassis_pos.x, 0.0f);
        CLOSE(control_para.chassis_pos.y, expected_y);
        odom_step(1U, 100, -100, angle, 2U);
        CLOSE(control_para.chassis_pos.y, 2.0f * expected_y);
        odom_step(1U, -100, 100, angle, 2U);
        CLOSE(control_para.chassis_pos.y, expected_y);
        odom_step(1U, -100, 100, angle, 2U);
        CLOSE(control_para.chassis_pos.y, 0.0f);
        Control_stop();
    }
    /* A 0 to 90 degree interval has a 45 degree midpoint. */
    odom_begin(0);
    odom_step(1U, 100, 0, 16384, 2U);
    CLOSE(control_para.chassis_pos.x, 0.0f);
    CLOSE(control_para.chassis_pos.y, 100.0f * scale);
    Control_stop();

    odom_begin(32586); /* Just below +179 degrees. */
    odom_step(3U, 100, -100, -32586, 255U);
    CHECK(ops9_direction == 2U && control_para.chassis_pos.x > 0.0f);
    CLOSE(control_para.chassis_pos.y, 0.0f);
    CLOSE(control_para.chassis_pos.z - 32586.0f * OPS9_PI / 32768.0f, 364.0f * OPS9_PI / 32768.0f);
    Control_stop();
    odom_begin(-32586);
    odom_step(3U, 100, -100, 32586, 2U);
    CHECK(control_para.chassis_pos.x > 0.0f);
    CLOSE(control_para.chassis_pos.y, 0.0f);
    CLOSE(control_para.chassis_pos.z + 32586.0f * OPS9_PI / 32768.0f, -364.0f * OPS9_PI / 32768.0f);
    Control_stop();
    puts("PASS odometry: tick/counter wrap, wheel rate/totals, four directions, world-axis polarity, and both yaw wraps");
}

static void test_odom_brackets(void)
{
    const float forward = 40.0f * 0.7071067811865475f *
        (2.0f * OPS9_PI * OPS9_WHEEL_RADIUS_M / OPS9_ENCODER_PULSES);
    uint32_t t0;
    odom_begin(0);
    t0 = clock_ms;
    /* Two angle frames arrive before the foreground gets to sample the wheels.
     * The 20 pulse interval must be split 40/60 across their boundary. */
    clock_ms += 4U;
    yaw_feed(4096);
    yaw_feed(8192); /* Same receive tick: use the last pending angle. */
    clock_ms += 6U;
    yaw_feed(16384);
    add_wheel_pulses(20, -20);
    Control_task(2U);
    CHECK(control_para.pose_valid != 0U && control_para.pose_tick_ms == t0 + 10U);
    CLOSE(control_para.chassis_pos.x, -forward * (0.4f * cosf(OPS9_PI / 8.0f) + 0.6f * cosf(3.0f * OPS9_PI / 8.0f)));
    CLOSE(control_para.chassis_pos.y, forward * (0.4f * sinf(OPS9_PI / 8.0f) + 0.6f * sinf(3.0f * OPS9_PI / 8.0f)));
    CLOSE(control_para.chassis_pos.z, OPS9_PI / 2.0f);
    Control_stop();

    /* START between angle samples: interpolation does not include the earlier
     * wheel motion or turn the pose into a START-relative heading. */
    imu_reset(); boot_zero_complete_for_test();
    clock_ms += 40U;
    yaw_feed(0);
    clock_ms += 5U;
    add_wheel_pulses(3000, -3000);
    begin_control();
    clock_ms += 5U;
    add_wheel_pulses(20, -20);
    yaw_feed(16384);
    Control_task(2U);
    CHECK(control_para.pose_tick_ms == clock_ms);
    CLOSE(control_para.chassis_pos.x, -forward * cosf(3.0f * OPS9_PI / 8.0f));
    CLOSE(control_para.chassis_pos.y, forward * sinf(3.0f * OPS9_PI / 8.0f));
    CLOSE(control_para.chassis_pos.z, OPS9_PI / 2.0f);
    Control_stop();

    imu_reset(); boot_zero_complete_for_test();
    clock_ms = UINT32_MAX - 2U;
    yaw_feed(0);
    clock_ms += 1U;
    yaw_feed(0);
    begin_control();
    odom_step(3U, 20, -20, 0, 2U);
    CHECK(control_para.pose_tick_ms == 1U);
    CLOSE(control_para.chassis_pos.x, -forward);
    CLOSE(control_para.chassis_pos.y, 0.0f);
    Control_stop();
    puts("PASS odometry brackets: coalesced angle tick, interval splitting, START baseline and uint32 wrap");
}

static void test_odom_variable_motion(void)
{
    const float forward = 40.0f * 0.7071067811865475f *
        (2.0f * OPS9_PI * OPS9_WHEEL_RADIUS_M / OPS9_ENCODER_PULSES);
    const float early = OPS9_PI / 160.0f;
    const float late = OPS9_PI / 2.0f - early;
    uint32_t t0;
    odom_begin(0);
    t0 = clock_ms;
    clock_ms += 1U;
    add_wheel_pulses(20, -20);
    Control_task(2U);
    clock_ms += 38U;
    Control_task(2U);
    /* Move backwards at the end of the bracket. Net pulse count is zero,
     * but the two displacements must rotate into different directions. */
    odom_step(1U, -20, 20, 16384, 2U);
    CHECK(control_para.pose_tick_ms == t0 + 40U && encoder_para[0].total_count == 0);
    CLOSE(control_para.chassis_pos.x, -forward * (cosf(early) - cosf(late)));
    CLOSE(control_para.chassis_pos.y, forward * (sinf(early) - sinf(late)));
    Control_stop();
    puts("PASS odometry: zero-net wheel pulses at different headings produce the correct nonzero displacement");
}

static void test_odom_async_turn(unsigned imu_period_ms, uint8_t gyro_enabled, int turn_sign)
{
    unsigned tick;
    int32_t old_pulses = 0;
    uint32_t t0;
    float legacy_x = 0.0f, legacy_y = 0.0f, legacy_yaw = 0.0f;
    float error_mm, legacy_error_mm;
    const float pulse_m = 2.0f * OPS9_PI * OPS9_WHEEL_RADIUS_M / OPS9_ENCODER_PULSES;
    const float expected_x = -2.0f / OPS9_PI;
    const float expected_y = -(float)turn_sign * expected_x;
    odom_begin(0);
    t0 = clock_ms;
    for (tick = 1U; tick <= 1000U; ++tick)
    {
        const int32_t pulses = (int32_t)lroundf((float)tick * 0.001f * 0.7071067811865475f / pulse_m);
        const int32_t increment = pulses - old_pulses;
        const float body_m = (float)increment * 1.414213562373095f * pulse_m;
        float next_yaw = legacy_yaw, legacy_mid;
        clock_ms = t0 + tick;
        if (tick % imu_period_ms == 0U)
        {
            if (gyro_enabled != 0U) gyro_feed((int16_t)(1475 * turn_sign), 2500);
            yaw_feed((int16_t)((int)(tick * 16384U / 1000U) * turn_sign));
            next_yaw = imu_para.yaw;
        }
        legacy_mid = legacy_yaw + 0.5f * shortest_yaw_delta(legacy_yaw, next_yaw);
        legacy_x -= body_m * cosf(legacy_mid);
        legacy_y += body_m * sinf(legacy_mid);
        legacy_yaw = next_yaw;
        add_wheel_pulses(increment, -increment);
        old_pulses = pulses;
        Control_task(2U);
        CHECK(control_para.pose_valid != 0U);
        if (tick < imu_period_ms)
            CHECK(control_para.pose_tick_ms == t0 && control_para.chassis_pos.x == 0.0f);
    }
    /* Let the bounded foreground catch up without fabricating more motion. */
    for (tick = 1U; tick <= 20U; ++tick)
    {
        clock_ms = t0 + 1000U + tick;
        Control_task(2U);
        CHECK(control_para.pose_valid != 0U);
    }
    CHECK(control_para.pose_tick_ms == t0 + 1000U);
    CHECK(encoder_para[0].total_count == old_pulses && encoder_para[1].total_count == -old_pulses);
    CLOSE(control_para.chassis_pos.z, legacy_yaw);
    error_mm = 1000.0f * hypotf(control_para.chassis_pos.x - expected_x, control_para.chassis_pos.y - expected_y);
    legacy_error_mm = 1000.0f * hypotf(legacy_x - expected_x, legacy_y - expected_y);
    CHECK(error_mm < 1.0f && error_mm < legacy_error_mm * 0.2f);
    printf("PASS aligned turn: IMU period=%u ms gyro=%u turn=%+d end error %.3f -> %.3f mm\n",
        imu_period_ms, (unsigned)gyro_enabled, turn_sign, (double)legacy_error_mm, (double)error_mm);
    Control_stop();
}

static void test_odom_lost_history(void)
{
    unsigned i;
    odom_begin(0);
    clock_ms += 1U;
    add_wheel_pulses(200, -200);
    Control_task(2U);
    clock_ms += OPS9_ODOM_MAX_YAW_GAP_MS;
    yaw_feed(16384); /* A newly received angle cannot hide the preceding gap. */
    Control_task(2U);
    CHECK(control_para.pose_valid == 0U && control_para.chassis_pos.x == 0.0f);
    clock_ms += 1U;
    yaw_feed(16384);
    Control_task(2U);
    CHECK(control_para.pose_valid == 0U);
    Control_stop();

    odom_begin(0);
    clock_ms += OPS9_ODOM_MAX_YAW_GAP_MS + 1U;
    Control_task(2U);
    CHECK(control_para.pose_valid == 0U);
    Control_stop();

    odom_begin(0);
    IMU_uart_error_recover();
    IMU_check_task();
    clock_ms += 1U;
    yaw_feed(0);
    Control_task(2U);
    CHECK(imu_para.frame_valid != 0U && control_para.pose_valid == 0U);
    Control_stop();

    odom_begin(0);
    for (i = 1U; i <= IMU_HEADING_QUEUE_LEN; ++i)
    {
        clock_ms += 1U;
        yaw_feed((int16_t)i);
    }
    Control_task(2U);
    CHECK(control_para.pose_valid == 0U && control_para.chassis_pos.x == 0.0f);
    Control_stop();
    puts("PASS odometry: timeout, delayed/recovered frames and RX/history overflow cannot revive a broken timeline");
}
#else
static void test_imu_only(void)
{
    uint32_t starts = timer_starts;
    unsigned i;
    float previous_yaw;
    imu_reset();
    boot_zero_complete_for_test();
    yaw_feed(-30000);
    encoder_para[0].count = 123;
    encoder_para[0].total_count = 456;
    encoder_para[1].rate = 10.0f;
    begin_control();
    CHECK(timer_starts == starts);
    finish_tx();
    huart2.gState = HAL_UART_STATE_READY;
    robot_test_start();
    CHECK(get_encoder_para_point(2U) == NULL);
    for (i = 0U; i < 256U; ++i)
    {
        int16_t raw = (int16_t)(-30000 + (int)i * 200);
        /* Inject counter changes and direction changes despite absent wheels. */
        mock_tim1.CNT = (i * 7919U) & 0xFFFFU;
        mock_tim2.CNT = (65535U - i * 131U) & 0xFFFFU;
        wheel_direction[0] = (i & 1U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
        wheel_direction[1] = (i & 2U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
        clock_ms += OPS9_TX_PERIOD_MS;
        yaw_feed(raw);
        Control_task(OPS9_DEFAULT_DIRECTION);
        CHECK(encoder_para[0].count == 0 && encoder_para[1].count == 0);
        CHECK(encoder_para[0].total_count == 0 && encoder_para[1].total_count == 0);
        CHECK(encoder_para[0].rate == 0.0f && encoder_para[1].rate == 0.0f);
        CHECK(control_para.pose_valid != 0U);
        CHECK(control_para.chassis_pos.x == 0.0f && control_para.chassis_pos.y == 0.0f);
        CLOSE(control_para.chassis_pos.z, (float)raw * OPS9_PI / 32768.0f);
        finish_tx();
        huart2.gState = HAL_UART_STATE_READY;
        Robot_com_send_data();
        check_transmitted_pose(0.0f, 0.0f, control_para.chassis_pos.z);
    }
    CHECK(timer_starts == starts);
    Control_stop();
    yaw_feed(32586);
    begin_control();
    previous_yaw = control_para.chassis_pos.z;
    yaw_feed(-32586);
    Control_task(OPS9_DEFAULT_DIRECTION);
    CLOSE(control_para.chassis_pos.z - previous_yaw, 364.0f * OPS9_PI / 32768.0f);
    CHECK(control_para.chassis_pos.x == 0.0f && control_para.chassis_pos.y == 0.0f);
    clock_ms += OPS9_IMU_TIMEOUT_MS + 1U;
    IMU_check_task();
    Control_task(OPS9_DEFAULT_DIRECTION);
    CHECK(control_para.pose_valid == 0U);
    puts("PASS IMU-only: counters not started, injected pulses ignored, x/y zero, yaw and CRC telemetry live, unwrap/stale checks");
}
#endif

static void test_robot_protocol(void)
{
    uint8_t command, active_copy[ROBOT_TX_BUFFER_LEN];
    uint16_t active_length;
    unsigned i;
    uint32_t count;
    clock_ms = 0U;
    command_result = HAL_OK;
    finish_tx();
    huart2.gState = HAL_UART_STATE_READY;
    robot_test_start();
    CHECK(robot_com_para.robot_com_control_point != NULL);
    command_feed(0xC5U);
    command_feed(0x32U);
    CHECK(Robot_com_take_command(&command) != 0U && command == 0x32U);
    CHECK(Robot_com_take_command(&command) == 0U);
    command_feed(0xC5U); command_feed(0xC5U); command_feed(0x33U);
    CHECK(Robot_com_take_command(&command) != 0U && command == 0x33U);
    command_feed(0xC5U); command_feed(0x99U);
    CHECK(Robot_com_take_command(&command) == 0U);
    command_feed(0xC5U);
    clock_ms += OPS9_COMMAND_TIMEOUT_MS + 1U;
    command_feed(0x22U);
    CHECK(Robot_com_take_command(&command) == 0U);
    command_feed(0xC5U); command_feed(0x22U);
    command_feed(0xC5U); command_feed(0x30U);
    CHECK(Robot_com_take_command(&command) != 0U && command == 0x22U);
    CHECK(Robot_com_take_command(&command) != 0U && command == 0x30U);
    for (i = 0U; i < 10U; ++i) { command_feed(0xC5U); command_feed(0x31U); }
    CHECK(robot_com_para.rx_overflow_count == 3U);
    for (i = 0U; i < 7U; ++i) CHECK(Robot_com_take_command(&command) != 0U && command == 0x31U);
    CHECK(Robot_com_take_command(&command) == 0U);
    count = irq_rx_starts;
    Robot_com_uart_error_recover();
    CHECK(irq_rx_starts == count);
    Robot_com_check_task();
    CHECK(irq_rx_starts == count + 1U);
    control_para.chassis_pos.x = 1.0f;
    control_para.chassis_pos.y = -2.5f;
    control_para.chassis_pos.z = 0.0f;
    Robot_com_set_streaming(1U);
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    check_transmitted_pose(1.0f, -2.5f, 0.0f);
#if OPS9_TX_ASCII
    CHECK(strncmp((char *)inflight_tx, "X=1000.0,Y=-2500.0,A=0.0,N=", sizeof("X=1000.0,Y=-2500.0,A=0.0,N=") - 1U) == 0);
#else
    CHECK(memcmp(inflight_tx + 1, "\x00\x00\x80\x3F\x00\x00\x20\xC0\x00\x00\x00\x00", 12U) == 0);
#endif
    active_length = inflight_size;
    memcpy(active_copy, inflight_tx, active_length);
    count = tx_starts;
    control_para.chassis_pos.x = 42.0f;
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    CHECK(tx_starts == count && robot_com_para.tx_drop_count == 0U && tx_count == 2U);
    CHECK(inflight_size == active_length);
    CHECK(memcmp(inflight_tx, active_copy, active_length) == 0);
    finish_tx();
    huart2.gState = HAL_UART_STATE_READY;
    clock_ms += OPS9_TX_PERIOD_MS;
    Robot_com_send_data();
    CHECK(tx_starts == count + 2U);
    check_transmitted_pose(42.0f, -2.5f, 0.0f);
    puts("PASS robot: immediate 2-byte commands, resync, timeout, burst queue, RX recovery, binary32/CRC8, busy-buffer ownership");
}

static void text_feed(const char *text)
{
    while (*text != '\0') command_feed((uint8_t)*text++);
}

static void session_step(uint32_t elapsed)
{
    clock_ms += elapsed;
    IMU_check_task();
    if (yaw_reset_requested != 0U)
    {
        yaw_reset_requested = 0U;
        yaw_feed(0);
    }
    Robot_com_check_task();
    Ops9_session_task();
    Robot_com_check_task();
}

static void session_start_request(void)
{
    text_feed("START\r\n");
    session_step(1U);
    if (Ops9_session_state() == OPS9_CALIBRATING)
    {
        yaw_feed(0);
        session_step(1U);
        if (Ops9_session_state() == OPS9_CALIBRATING)
        {
            yaw_feed(0);
            session_step(1U);
        }
    }
    CHECK(Ops9_session_state() == OPS9_RUNNING);
    CHECK(imu_para.hw_cal_status == IMU_HW_CAL_IDLE);
}

static void session_finish_zero(void)
{
    session_step(1U);
    CHECK(Ops9_session_state() == OPS9_RUNNING);
    yaw_feed(0);
    session_step(1U);
    CHECK(Ops9_session_state() == OPS9_RUNNING);
    finish_tx();
}

#if OPS9_ENCODER_ENABLED
static void test_time_alignment_session(void)
{
    uint32_t pose_count, cancel_count, t0;
    float frozen_x;
    finish_tx();
    imu_reset();
    Robot_com_init();
    Ops9_session_init();
    boot_zero_complete_for_test();
    clock_ms += 2U; /* START deliberately falls between two IMU frames. */
    text_feed("START\n");
    Ops9_session_task();
    CHECK(Ops9_session_state() == OPS9_RUNNING && last_reported_pose_ms == control_para.pose_tick_ms);
    t0 = clock_ms;
    finish_tx();
    add_wheel_pulses(20, -20);
    session_step(OPS9_TX_PERIOD_MS);
    finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == 0U && control_para.pose_tick_ms == t0);
    yaw_feed(1000);
    Ops9_session_task(); /* Consumes the bracket even in the same tick as the wheel read. */
    CHECK(control_para.pose_tick_ms == clock_ms && control_para.chassis_pos.x < 0.0f);
    CHECK(last_reported_pose_ms == control_para.pose_tick_ms);
    finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == 1U);
    pose_count = robot_com_para.tx_pose_completed_count;
    cancel_count = robot_com_para.tx_cancel_count;
    session_step(2U * OPS9_TX_PERIOD_MS);
    finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == pose_count); /* No fresh sequence on an unchanged snapshot. */

    uart_tx_result = HAL_BUSY;
    clock_ms += 1U;
    add_wheel_pulses(20, -20);
    yaw_feed(1000);
    Ops9_session_task();
    CHECK(tx_count != 0U && tx_active == 0U);
    CHECK(robot_com_para.tx_sample_count == 3U && robot_com_para.tx_drop_count == 1U);
    frozen_x = control_para.chassis_pos.x;
    clock_ms += OPS9_ODOM_MAX_YAW_GAP_MS + 1U;
    yaw_feed(16000); /* Fresh angle, but an unbridgeable gap before it. */
    text_feed("STATUS\n");
    Ops9_session_task();
    CHECK(Ops9_session_state() == OPS9_POSE_ERROR && streaming == 0U);
    CHECK(control_para.pose_valid == 0U && imu_para.frame_valid != 0U);
    CHECK(robot_com_para.tx_cancel_count == cancel_count + 1U);
    CLOSE(control_para.chassis_pos.x, frozen_x);
    uart_tx_result = HAL_OK;
    finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == pose_count);
#if OPS9_TX_ASCII
    CHECK(strncmp(last_reply, "STATE=ERROR,", 12U) == 0);
#endif
    clock_ms += 1U;
    yaw_feed(16000);
    text_feed("STATUS\n");
    Ops9_session_task();
    finish_tx();
    CHECK(Ops9_session_state() == OPS9_POSE_ERROR && robot_com_para.tx_pose_completed_count == pose_count);
    add_wheel_pulses(1000, -1000); /* Never counted into the new origin. */
    text_feed("START\n");
    Ops9_session_task();
    CHECK(Ops9_session_state() == OPS9_RUNNING && streaming != 0U);
    CHECK(control_para.chassis_pos.x == 0.0f && control_para.chassis_pos.y == 0.0f);
    CHECK(encoder_para[0].total_count == 0 && wheel_head == wheel_tail);
    CLOSE(control_para.chassis_pos.z, imu_para.yaw);
    finish_tx();
    puts("PASS session: no unaligned/duplicate pose, history loss cancels queued pose, restart establishes a clean origin");
}
#endif

static void test_start_waits_for_boot_zero(void)
{
    uint32_t configs;
    finish_tx();
    imu_reset(); Robot_com_init(); Ops9_session_init();
    text_feed("START\r\n");
    Ops9_session_task();
    yaw_feed(5000);
    Ops9_session_task();
    CHECK(Ops9_session_state() == OPS9_CALIBRATING);
    CHECK(config_command_count == 0U && streaming == 0U);
    clock_ms = OPS9_IMU_BOOT_ZERO_RETRY_MS;
    IMU_check_task(); /* Deliberately withhold the sensor's zero response. */
    Ops9_session_task();
    CHECK(config_command_count == 1U && yaw_reset_requested != 0U);
    CHECK(Ops9_session_state() == OPS9_CALIBRATING);
    yaw_reset_requested = 0U;
    yaw_feed(0);
    Ops9_session_task();
    CHECK(Ops9_session_state() == OPS9_RUNNING && IMU_boot_zero_pending() == 0U);
    configs = config_command_count;
    clock_ms += OPS9_IMU_BOOT_ZERO_RETRY_MS;
    yaw_feed(1000);
    Ops9_session_task();
    CHECK(config_command_count == configs); /* No background reset after READY. */
    finish_tx();

    imu_reset(); Robot_com_init(); Ops9_session_init();
    text_feed("START\r\n"); Ops9_session_task();
    clock_ms = OPS9_IMU_BOOT_ZERO_TIMEOUT_MS - 1U;
    yaw_feed(1000); Ops9_session_task();
    CHECK(Ops9_session_state() == OPS9_CALIBRATING);
    clock_ms++;
    yaw_feed(1000); Ops9_session_task();
    CHECK(IMU_boot_zero_done() == 0U && IMU_boot_zero_pending() != 0U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START);
    finish_tx();
#if OPS9_TX_ASCII
    CHECK(strstr(last_reply, "ERR,IMU_ZERO_TIMEOUT") != NULL);
#endif
    puts("PASS START gate: READY requires successful reset and fresh zero feedback; timeout is an error; no reset after READY");
}

static void test_boot_zero_failure_boundaries(void)
{
    uint32_t attempts;
    finish_tx();
    imu_reset(); Robot_com_init(); Ops9_session_init();
    yaw_feed(0); /* A pre-command zero must still send the authorized 0x76. */
    CHECK(IMU_boot_zero_done() == 0U);
    text_feed("IMUCAL\r\n"); Ops9_session_task(); finish_tx();
    CHECK(IMU_hw_bias_calibration_start() == 0U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START && boot_zero_active != 0U);
    CHECK(imu_para.hw_cal_status == IMU_HW_CAL_IDLE && config_command_count == 0U);
#if OPS9_TX_ASCII
    CHECK(strcmp(last_reply, "ERR,IMU_ZERO_PENDING\r\n") == 0);
#endif
    clock_ms = OPS9_IMU_BOOT_ZERO_RETRY_MS;
    IMU_check_task();
    CHECK(config_command_count == 1U && IMU_boot_zero_done() == 0U);
    yaw_reset_requested = 0U;
    yaw_feed(0);
    CHECK(IMU_boot_zero_done() != 0U);

    imu_reset(); Robot_com_init(); Ops9_session_init();
    config_result = HAL_BUSY;
    text_feed("START\r\n"); Ops9_session_task();
    clock_ms = OPS9_IMU_BOOT_ZERO_RETRY_MS;
    yaw_feed(1234); Ops9_session_task();
    CHECK(IMU_boot_zero_done() == 0U && Ops9_session_state() == OPS9_CALIBRATING);
    CHECK(config_command_count == 1U && yaw_reset_requested == 0U);
    attempts = config_command_count;
    clock_ms += OPS9_IMU_BOOT_ZERO_RETRY_MS;
    IMU_check_task(); /* No new angle frame, so no UART retry. */
    CHECK(config_command_count == attempts);
    config_result = HAL_OK;
    yaw_feed(1234);
    CHECK(config_command_count == attempts + 1U);
    CHECK(IMU_boot_zero_error() == IMU_BOOT_ZERO_NO_ERROR && IMU_boot_zero_done() == 0U);
    yaw_reset_requested = 0U;
    yaw_feed(0); Ops9_session_task();
    CHECK(Ops9_session_state() == OPS9_RUNNING && IMU_boot_zero_done() != 0U);
    finish_tx();

    imu_reset(); Robot_com_init(); Ops9_session_init();
    config_result = HAL_TIMEOUT;
    text_feed("START\r\n"); Ops9_session_task();
    clock_ms = OPS9_IMU_BOOT_ZERO_RETRY_MS;
    yaw_feed(1234); Ops9_session_task();
    clock_ms = OPS9_IMU_BOOT_ZERO_TIMEOUT_MS;
    yaw_feed(1234); Ops9_session_task(); finish_tx();
    CHECK(IMU_boot_zero_error() == IMU_BOOT_ZERO_TX_ERROR);
    CHECK(IMU_boot_zero_done() == 0U && IMU_boot_zero_pending() != 0U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START && streaming == 0U);
#if OPS9_TX_ASCII
    CHECK(strcmp(last_reply, "ERR,IMU_ZERO_TX\r\n") == 0);
#endif
    config_result = HAL_OK; attempts = config_command_count;
    clock_ms += OPS9_IMU_BOOT_ZERO_RETRY_MS;
    yaw_feed(0); text_feed("START\r\nIMUCAL\r\n"); Ops9_session_task(); finish_tx();
    CHECK(Ops9_session_state() == OPS9_WAIT_START && config_command_count == attempts);
    CHECK(IMU_boot_zero_done() == 0U && imu_para.hw_cal_status == IMU_HW_CAL_IDLE);

    imu_reset(); Robot_com_init(); Ops9_session_init();
    text_feed("START\r\n"); Ops9_session_task();
    clock_ms = OPS9_IMU_BOOT_ZERO_TIMEOUT_MS;
    IMU_check_task(); Ops9_session_task(); finish_tx();
    CHECK(IMU_boot_zero_error() == IMU_BOOT_ZERO_TIMEOUT && config_command_count == 0U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START && IMU_boot_zero_pending() != 0U);
    puts("PASS boot boundaries: IMUCAL preserves pending reset; initial zero still sends 0x76; fresh-frame TX retry; TX/no-data timeout never READY");
}

static void test_hw_calibration_stop_retry(void)
{
    unsigned scenario;
    uint32_t configs;
    for (scenario = 0U; scenario < 4U; ++scenario)
    {
        finish_tx();
        imu_reset(); Robot_com_init(); Ops9_session_init();
        boot_zero_complete_for_test(); config_command_count = 0U;
        text_feed("IMUCAL\r\n"); Ops9_session_task();
        IMU_check_task();
        clock_ms += OPS9_IMU_COMMAND_GAP_MS; IMU_check_task();
        CHECK(imu_para.hw_cal_status == IMU_HW_CAL_RUNNING);
        if ((scenario & 2U) != 0U)
        {
            text_feed("IMUCANCEL\r\n"); Ops9_session_task();
        }
        else
        {
            clock_ms += OPS9_IMU_HW_BIAS_CAL_MS; IMU_check_task();
        }
        CHECK(hw_cal_phase == IMU_HW_CAL_PHASE_UNLOCK_STOP);
        if ((scenario & 1U) != 0U)
        {
            IMU_check_task(); /* Exit unlock succeeds; only 0x48=0 will fail. */
            clock_ms += OPS9_IMU_COMMAND_GAP_MS;
        }
        config_result = HAL_TIMEOUT; IMU_check_task(); Ops9_session_task();
        CHECK(imu_para.hw_cal_status == IMU_HW_CAL_TX_ERROR);
        CHECK(hw_cal_phase != IMU_HW_CAL_PHASE_IDLE);
        configs = config_command_count;
        clock_ms += OPS9_IMU_COMMAND_GAP_MS; IMU_check_task();
        CHECK(config_command_count == configs); /* Wait for explicit retry. */
        finish_tx();
        text_feed("START\r\n"); Ops9_session_task(); finish_tx();
        CHECK(Ops9_session_state() == OPS9_WAIT_START && streaming == 0U);
#if OPS9_TX_ASCII
        CHECK(strcmp(last_reply, "ERR,IMUCAL_ACTIVE\r\n") == 0);
#endif
        text_feed("IMUCAL\r\n"); Ops9_session_task(); finish_tx();
        CHECK(config_command_count == configs && hw_cal_phase != IMU_HW_CAL_PHASE_IDLE);
#if OPS9_TX_ASCII
        CHECK(strcmp(last_reply, "ERR,IMUCAL_BUSY\r\n") == 0);
#endif
        text_feed("IMUCANCEL\r\n"); Ops9_session_task();
        CHECK(hw_cal_phase == IMU_HW_CAL_PHASE_UNLOCK_STOP);
        CHECK(imu_para.hw_cal_status == IMU_HW_CAL_STOPPING);
        config_result = HAL_OK; IMU_check_task();
        CHECK(config_command_count == configs + 1U);
        CHECK(memcmp(config_commands[configs], "\xFF\xAA\x69\x88\xB5", 5U) == 0);
        clock_ms += OPS9_IMU_COMMAND_GAP_MS; IMU_check_task();
        CHECK(config_command_count == configs + 2U);
        CHECK(memcmp(config_commands[configs + 1U], "\xFF\xAA\x48\x00\x00", 5U) == 0);
        CHECK(imu_para.hw_cal_status == IMU_HW_CAL_CANCELLED && hw_cal_phase == IMU_HW_CAL_PHASE_IDLE);
        Ops9_session_task(); finish_tx();
        yaw_feed(0); text_feed("START\r\n"); Ops9_session_task();
#if OPS9_ENCODER_ENABLED
        /* The mock was silent during calibration; confirm the resumed cadence. */
        if (Ops9_session_state() == OPS9_CALIBRATING)
        {
            ++clock_ms;
            yaw_feed(0);
            Ops9_session_task();
        }
#endif
        CHECK(Ops9_session_state() == OPS9_RUNNING && streaming != 0U);
        finish_tx();
    }
    puts("PASS RKMODE TX recovery: failed exit unlock/stop keep START and IMUCAL blocked; IMUCANCEL retries SDK exit for timed and cancelled calibration");
}

static void test_start_session(void)
{
    uint32_t sends, configs, resets;
    uint8_t command;
    unsigned i;
    finish_tx();
    clock_ms = 0U;
    config_command_count = 0U;
    config_result = dma_result = uart_tx_result = HAL_OK;
    IMU_init();
    Control_init();
    Robot_com_init();
    Ops9_session_init();
    sends = tx_starts;
    CHECK(clock_ms == 0U && config_command_count == 0U);
    for (i = 0U; i < 2000U; ++i) { yaw_feed(10000); session_step(1U); }
    CHECK(tx_starts == sends && robot_com_para.tx_sample_count == 0U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START);
    CHECK(imu_para.hw_cal_status == IMU_HW_CAL_IDLE);
    text_feed("ST"); session_step(1U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START);
    text_feed("ART\r\n"); session_step(1U); session_step(1U);
    CHECK(Ops9_session_state() == OPS9_RUNNING && imu_para.hw_cal_status == IMU_HW_CAL_IDLE);
    configs = config_command_count;
    text_feed("START\nSTATUS\n"); session_step(10U);
    CHECK(config_command_count == configs);
    finish_tx();
#if OPS9_TX_ASCII
    CHECK(strstr(last_reply, "STATE=RUNNING") != NULL);
#endif
    text_feed("STOP\r\n"); session_step(1U); finish_tx(); session_step(1000U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START && config_command_count == configs);
    session_start_request();
    yaw_feed(10000); session_step(1U);
    CHECK(Ops9_session_state() == OPS9_RUNNING && robot_com_para.tx_sample_count == 0U);
    session_start_request(); session_finish_zero();
    CHECK(control_para.chassis_pos.x == 0.0f && control_para.chassis_pos.y == 0.0f);
    CHECK(robot_com_para.tx_sample_count == 0U);
    clock_ms += OPS9_TX_PERIOD_MS;
    yaw_feed(0);
    Ops9_session_task(); finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == 1U);
    configs = config_command_count;
    control_para.chassis_pos.x = 0.125f;
    text_feed("start\n"); session_step(1U); finish_tx();
    CHECK(Ops9_session_state() == OPS9_RUNNING && config_command_count == configs);
    CLOSE(control_para.chassis_pos.x, 0.125f);
    text_feed("STOP\n"); session_step(1U); finish_tx();
    sends = tx_starts;
    session_step(5000U);
    CHECK(tx_starts == sends && Ops9_session_state() == OPS9_WAIT_START);
    config_result = HAL_OK;
    finish_tx();
    text_feed("STA"); clock_ms += OPS9_TEXT_COMMAND_TIMEOUT_MS + 1U;
    text_feed("RT\n");
    CHECK(Robot_com_take_command(&command) == 0U);
    text_feed("START_TOO_LONG_123456789\nSTART\n");
    CHECK(Robot_com_take_command(&command) != 0U && command == ROBOT_CMD_START);
    CHECK(Robot_com_take_command(&command) == 0U);
    text_feed("IMUCAL\r\nIMUCANCEL\r\n");
    CHECK(Robot_com_take_command(&command) != 0U && command == ROBOT_CMD_IMU_CAL);
    CHECK(Robot_com_take_command(&command) != 0U && command == ROBOT_CMD_IMU_CAL_CANCEL);
    command_feed(ROBOT_CMD_HEADER); command_feed(ROBOT_CMD_IMU_CAL);
    CHECK(Robot_com_take_command(&command) != 0U && command == ROBOT_CMD_IMU_CAL);
    command_feed(ROBOT_CMD_HEADER); command_feed(ROBOT_CMD_IMU_CAL_CANCEL);
    CHECK(Robot_com_take_command(&command) != 0U && command == ROBOT_CMD_IMU_CAL_CANCEL);
    command_feed(0xC5U); command_feed(ROBOT_CMD_STOP); session_step(1U);
    CHECK(Ops9_session_state() == OPS9_WAIT_START);
    resets = reset_calls;
    command_feed(0xC5U); command_feed(0x22U); session_step(1U);
    CHECK(reset_calls == resets + 1U);
    finish_tx();
    puts("PASS session: boot zero, fragmented START, STOP, fresh IMU start, duplicate START, text/binary calibration commands");
}

static void test_tx_transport(void)
{
    uint8_t active_copy[ROBOT_TX_BUFFER_LEN];
    uint16_t length;
    unsigned i;
    uint32_t timeout_count;
    robot_test_start();
    control_para.chassis_pos.x = control_para.chassis_pos.y = control_para.chassis_pos.z = 0.0f;
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    length = inflight_size; memcpy(active_copy, inflight_tx, length);
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    CHECK(tx_count == 2U && robot_com_para.tx_drop_count == 0U);
    CHECK(memcmp(active_copy, inflight_tx, length) == 0);
    finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == 2U);
    robot_test_start();
    uart_tx_result = HAL_BUSY;
    for (i = 0U; i < ROBOT_TX_QUEUE_LEN; ++i) { clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data(); }
    CHECK(tx_count == ROBOT_TX_QUEUE_LEN && robot_com_para.tx_drop_count == 0U);
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    CHECK(robot_com_para.tx_drop_count == 1U && robot_com_para.tx_queue_peak == ROBOT_TX_QUEUE_LEN);
    uart_tx_result = HAL_OK; finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == ROBOT_TX_QUEUE_LEN && tx_count == 0U);
    robot_test_start();
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    clock_ms += OPS9_TX_TIMEOUT_MS; Robot_com_check_task();
    CHECK(tx_count == 0U && robot_com_para.tx_drop_count == 1U && robot_com_para.tx_timeout_count == 1U);
    timeout_count = robot_com_para.tx_timeout_count;
    Robot_com_check_task(); CHECK(robot_com_para.tx_timeout_count == timeout_count);
    robot_test_start(); uart_tx_result = HAL_ERROR;
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    CHECK(tx_count == 0U && robot_com_para.tx_error_count == 1U && robot_com_para.tx_drop_count == 1U);
    uart_tx_result = HAL_OK;
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data(); finish_tx();
    CHECK(robot_com_para.tx_pose_completed_count == 1U);
    robot_test_start();
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    length = inflight_size; memcpy(active_copy, inflight_tx, length);
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    Robot_com_set_streaming(0U);
    CHECK(tx_count == 1U && robot_com_para.tx_cancel_count == 1U);
    CHECK(memcmp(active_copy, inflight_tx, length) == 0);
    finish_tx(); CHECK(tx_count == 0U);
    clock_ms = UINT32_MAX - 10U;
    robot_test_start();
    clock_ms = 10U;
    Robot_com_send_data(); finish_tx();
    CHECK(robot_com_para.tx_sample_count == 1U && robot_com_para.tx_drop_count == 0U);
    clock_ms += OPS9_TX_PERIOD_MS * 3U;
    Robot_com_send_data(); finish_tx();
    CHECK(robot_com_para.tx_sample_count == 4U && robot_com_para.tx_drop_count == 2U);
    robot_test_start();
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    huart2.ErrorCode = HAL_UART_ERROR_ORE;
    Robot_com_uart_error_recover(); Robot_com_check_task();
    CHECK(tx_active != 0U && robot_com_para.tx_drop_count == 0U);
    finish_tx();
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    huart2.ErrorCode = HAL_UART_ERROR_DMA;
    Robot_com_uart_error_recover(); Robot_com_check_task();
    CHECK(tx_active == 0U && robot_com_para.tx_drop_count == 1U);
    huart2.ErrorCode = 0U;
    puts("PASS TX: DMA ownership, busy retry, bounded queue, tick wrap, delayed slots, RX/TX error isolation, timeout recovery, STOP");
}

static void test_continuous_stream(void)
{
    const unsigned frames = 100000U;
    unsigned i;
#if OPS9_TX_ASCII
    ops9_ascii_receiver_t receiver;
    ops9_ascii_pose_t pose = {0};
    ops9_ascii_receiver_init(&receiver);
#endif
    robot_test_start();
    control_para.chassis_pos.x = control_para.chassis_pos.y = 0.0f;
    for (i = 0U; i < frames; ++i)
    {
        control_para.chassis_pos.z = (float)(i % 1000U) * 0.001f;
        clock_ms += OPS9_TX_PERIOD_MS;
        Robot_com_send_data();
        CHECK(tx_active != 0U);
#if OPS9_TX_ASCII
        CHECK(feed_ascii_test(&receiver, inflight_tx, inflight_size, &pose) == 1U);
        CHECK(pose.has_sequence != 0U && pose.sequence == i + 1U);
#else
        CHECK(inflight_size == 14U && inflight_tx[13] == crc8_reference(inflight_tx, 13U));
#endif
        finish_tx();
    }
    CHECK(robot_com_para.tx_sample_count == frames && robot_com_para.tx_pose_completed_count == frames);
    CHECK(robot_com_para.tx_drop_count == 0U && tx_count == 0U);
#if OPS9_TX_ASCII
    CHECK(receiver.missing_frames == 0U && receiver.bad_frames == 0U);
    /* A receiver-visible gap, duplication and uint32 rollover are distinguished. */
    robot_com_para.tx_sample_count += 2U;
    clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
    CHECK(feed_ascii_test(&receiver, inflight_tx, inflight_size, &pose) == 1U);
    CHECK(receiver.missing_frames == 2U);
    CHECK(feed_ascii_test(&receiver, inflight_tx, inflight_size, &pose) == 1U);
    CHECK(receiver.duplicate_frames == 1U); finish_tx();
    ops9_ascii_receiver_init(&receiver);
    robot_com_para.tx_sample_count = UINT32_MAX - 1U;
    for (i = 0U; i < 3U; ++i)
    {
        clock_ms += OPS9_TX_PERIOD_MS; Robot_com_send_data();
        CHECK(feed_ascii_test(&receiver, inflight_tx, inflight_size, &pose) == 1U); finish_tx();
    }
    CHECK(receiver.missing_frames == 0U && pose.sequence == 1U);
    CHECK(feed_ascii_test(&receiver, (const uint8_t *)"STATE=RUNNING,TX=9,RXOV=0\r\n", 27U, &pose) == 0U);
    CHECK(receiver.bad_frames == 0U);
#endif
    printf("PASS sustained stream: %u simulated frames; no queue loss or CRC errors under serviced DMA\n", frames);
}

int main(void)
{
    test_boot_yaw_zero();
    test_hw_bias_calibration();
    test_imu_frames();
    test_imu_filter();
    test_imu_recovery();
#if OPS9_ENCODER_ENABLED
    test_encoder_and_odometry();
    test_odom_brackets();
    test_odom_variable_motion();
    test_time_alignment_session();
    test_odom_async_turn(20U, 0U, 1);
    test_odom_async_turn(10U, 1U, 1);
    test_odom_async_turn(100U, 0U, -1);
#if OPS9_ODOM_MAX_YAW_GAP_MS >= 200U
    test_odom_async_turn(200U, 0U, 1); /* Maximum configured default gap. */
#endif
    test_odom_lost_history();
#else
    test_imu_only();
#endif
    test_robot_protocol();
#if OPS9_TX_ASCII
    test_ascii_protocol();
    test_ascii_imu_diagnostic();
#endif
    test_start_session();
    test_start_waits_for_boot_zero();
    test_boot_zero_failure_boundaries();
    test_hw_calibration_stop_retry();
    test_tx_transport();
    test_continuous_stream();
    CHECK(irq_mask == 0U);
    printf("PASS encoders=%u ASCII=%u: %u assertions against actual App/*.c and CRC code.\n",
        (unsigned)OPS9_ENCODER_ENABLED, (unsigned)OPS9_TX_ASCII, assertions);
    return 0;
}


