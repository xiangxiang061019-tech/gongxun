#include "imu.h"
#include "usart.h"
#include <string.h>
#include <math.h>

static volatile IMU_para_t imu_para;
static uint8_t imu_dma_data[OPS9_IMU_DMA_SIZE];
static uint8_t imu_frame[IMU_FRAME_LEN];
static uint16_t imu_dma_position;
static uint8_t imu_frame_length;
static volatile uint8_t imu_rx_active;
static volatile uint8_t imu_recover_pending;
static volatile uint8_t boot_zero_active;
static volatile imu_boot_zero_error_t boot_zero_error;
static uint8_t boot_zero_tx_succeeded;
static uint8_t boot_zero_tx_error_seen;
static uint32_t boot_zero_started_tick;
static uint32_t boot_zero_command_tick;
static uint32_t boot_zero_frame_count;
static float gyro_z_dps;
static float gyro_z_bias_dps;
static float imu_temperature_c;
static uint32_t gyro_received_tick;
static volatile uint8_t gyro_received;
static uint32_t kalman_last_tick;
static float kalman_estimate;
static float kalman_covariance;
static volatile uint8_t kalman_initialized;
static volatile uint8_t hw_cal_phase;
static uint8_t hw_cal_cancel_requested;
static uint32_t hw_cal_phase_tick;

#if OPS9_ENCODER_ENABLED
#define IMU_HEADING_QUEUE_LEN 32U /* One slot reserved; producer never overwrites unread data. */
static volatile imu_heading_sample_t heading_queue[IMU_HEADING_QUEUE_LEN];
static volatile uint8_t heading_head, heading_tail;
static volatile uint8_t heading_enabled, heading_lost;

static void IMU_heading_publish(uint32_t tick_ms, float yaw_rad)
{
    uint8_t next, previous;
    if (heading_enabled == 0U || heading_lost != 0U) return;
    if ((uint32_t)(tick_ms - imu_para.last_update_tick) > OPS9_ODOM_MAX_YAW_GAP_MS)
    {
        heading_lost = 1U;
        return;
    }
    /* At millisecond resolution there is no time to interpolate between
     * frames decoded in the same tick. Keep the newest pending measurement. */
    previous = (uint8_t)((heading_head + IMU_HEADING_QUEUE_LEN - 1U) % IMU_HEADING_QUEUE_LEN);
    if (heading_head != heading_tail && heading_queue[previous].tick_ms == tick_ms)
    {
        heading_queue[previous].yaw_rad = yaw_rad;
        return;
    }
    next = (uint8_t)((heading_head + 1U) % IMU_HEADING_QUEUE_LEN);
    if (next == heading_tail)
    {
        heading_lost = 1U;
        return;
    }
    heading_queue[heading_head].tick_ms = tick_ms;
    heading_queue[heading_head].yaw_rad = yaw_rad;
    heading_head = next;
}

uint8_t IMU_heading_begin(imu_heading_sample_t *anchor)
{
    uint8_t ready;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    ready = (uint8_t)(imu_para.frame_valid != 0U && imu_recover_pending == 0U &&
        imu_para.heading_gap_ms <= OPS9_ODOM_MAX_YAW_GAP_MS &&
        (uint32_t)(HAL_GetTick() - imu_para.last_update_tick) <= OPS9_ODOM_MAX_YAW_GAP_MS);
    heading_head = heading_tail = heading_lost = 0U;
    heading_enabled = ready;
    if (ready != 0U)
    {
        anchor->tick_ms = imu_para.last_update_tick;
        anchor->yaw_rad = imu_para.yaw;
    }
    __set_PRIMASK(irq_state);
    return ready;
}

void IMU_heading_end(void)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    heading_enabled = 0U;
    heading_head = heading_tail = 0U;
    __set_PRIMASK(irq_state);
}

uint8_t IMU_heading_healthy(void)
{
    uint8_t valid;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    valid = (uint8_t)(heading_enabled != 0U && heading_lost == 0U &&
        imu_para.frame_valid != 0U && imu_recover_pending == 0U &&
        (uint32_t)(HAL_GetTick() - imu_para.last_update_tick) <= OPS9_ODOM_MAX_YAW_GAP_MS);
    __set_PRIMASK(irq_state);
    return valid;
}

imu_heading_result_t IMU_heading_take(imu_heading_sample_t *sample)
{
    imu_heading_result_t result = IMU_HEADING_EMPTY;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    if (heading_enabled == 0U || heading_lost != 0U) result = IMU_HEADING_LOST;
    else if (heading_tail != heading_head)
    {
        *sample = heading_queue[heading_tail];
        heading_tail = (uint8_t)((heading_tail + 1U) % IMU_HEADING_QUEUE_LEN);
        result = IMU_HEADING_SAMPLE;
    }
    __set_PRIMASK(irq_state);
    return result;
}
#endif

enum
{
    IMU_HW_CAL_PHASE_IDLE = 0U,
    IMU_HW_CAL_PHASE_UNLOCK_START,
    IMU_HW_CAL_PHASE_SEND_START,
    IMU_HW_CAL_PHASE_WAIT,
    IMU_HW_CAL_PHASE_UNLOCK_STOP,
    IMU_HW_CAL_PHASE_SEND_STOP
};

/* Sliding frame parser: accepts fragmented/back-to-back frames and resyncs. */
static float imu_wrap_pi(float a)
{
    while (a > OPS9_PI) a -= 2.0f * OPS9_PI;
    while (a < -OPS9_PI) a += 2.0f * OPS9_PI;
    return a;
}

static void IMU_update_kalman(float measured_yaw, uint32_t now)
{
    float dt = (float)(now - kalman_last_tick) * 0.001f;
    float rate = (gyro_z_dps - gyro_z_bias_dps) * (OPS9_PI / 180.0f);
    float prediction;
    float q, r, innovation, gain;
    /* Angle-only HWT101 configurations remain usable.  Never integrate an
     * absent/stale rate, or mix a previous coordinate origin into a reset. */
    if (gyro_received == 0U ||
        (uint32_t)(now - gyro_received_tick) > OPS9_IMU_TIMEOUT_MS ||
        IMU_boot_zero_pending() != 0U || hw_cal_phase != IMU_HW_CAL_PHASE_IDLE)
    {
        kalman_initialized = 0U;
        imu_para.yaw = measured_yaw;
        imu_para.yaw_variance = 0.0f;
        return;
    }
    if (kalman_initialized == 0U || dt > 0.2f)
    {
        kalman_estimate = measured_yaw;
        kalman_covariance = 0.02f;
        kalman_initialized = 1U;
        kalman_last_tick = now;
        imu_para.yaw = measured_yaw;
        imu_para.yaw_variance = kalman_covariance;
        return;
    }
    kalman_last_tick = now;
    /* Multiple DMA frames can arrive in the same tick: dt=0 means no
     * prediction displacement, rather than a fabricated 10 ms turn. */
    prediction = imu_wrap_pi(kalman_estimate + rate * dt);
    q = OPS9_IMU_KALMAN_Q_BASE + OPS9_IMU_KALMAN_Q_RATE * fabsf(rate) * dt;
    kalman_covariance += q;
    r = OPS9_IMU_KALMAN_R_BASE + OPS9_IMU_KALMAN_R_RATE * fabsf(rate);
    innovation = imu_wrap_pi(measured_yaw - prediction);
    gain = kalman_covariance / (kalman_covariance + r);
    kalman_estimate = imu_wrap_pi(prediction + gain * innovation);
    kalman_covariance = (1.0f - gain) * kalman_covariance;
    imu_para.yaw = kalman_estimate;
    imu_para.yaw_variance = kalman_covariance;
}

static void IMU_receive_byte(uint8_t byte)
{
    uint8_t i;
    uint8_t sum = 0U;
    uint8_t offset;
    uint16_t word;
    int32_t signed_yaw;
    int16_t signed_gyro;
    float measured_yaw;

    if (imu_frame_length == 0U && byte != 0x55U)
    {
        return;
    }
    imu_frame[imu_frame_length++] = byte;
    if (imu_frame_length < IMU_FRAME_LEN)
    {
        return;
    }
    for (i = 0U; i < IMU_FRAME_LEN - 1U; ++i)
    {
        sum = (uint8_t)(sum + imu_frame[i]);
    }
    if (sum == imu_frame[IMU_FRAME_LEN - 1U] &&
        (imu_frame[1] == 0x52U || imu_frame[1] == 0x53U || imu_frame[1] == 0x5FU))
    {
        if (imu_frame[1] == 0x52U)
        {
            word = (uint16_t)((uint16_t)imu_frame[6] | ((uint16_t)imu_frame[7] << 8));
            signed_gyro = (int16_t)word;
            gyro_z_dps = (float)signed_gyro * OPS9_IMU_GYRO_RATE_DPS / 32768.0f;
            word = (uint16_t)((uint16_t)imu_frame[8] | ((uint16_t)imu_frame[9] << 8));
            imu_temperature_c = (float)(int16_t)word * 0.01f;
            gyro_z_bias_dps = OPS9_IMU_GYRO_BIAS_DPS +
                OPS9_IMU_GYRO_TEMP_SLOPE_DPS_PER_C *
                (imu_temperature_c - OPS9_IMU_GYRO_TEMP_REF_C);
            gyro_received_tick = HAL_GetTick();
            gyro_received = 1U;
            /* A small measured Z rate can also be a real slow turn; do not
             * learn it as stationary bias without an independent stillness
             * detector.  Use RKMODE or a measured residual bias instead. */
            imu_para.gyro_z_dps = gyro_z_dps;
            imu_para.gyro_z_bias_dps = gyro_z_bias_dps;
            imu_para.temperature_c = imu_temperature_c;
        }
        else if (imu_frame[1] == 0x53U)
        {
            uint32_t angle_tick = HAL_GetTick();
            word = (uint16_t)((uint16_t)imu_frame[6] | ((uint16_t)imu_frame[7] << 8));
            signed_yaw = word < 0x8000U ? (int32_t)word : (int32_t)word - 65536;
            measured_yaw = (float)signed_yaw * (OPS9_PI / 32768.0f);
            imu_para.raw_yaw = measured_yaw;
            IMU_update_kalman(measured_yaw, angle_tick);
#if OPS9_ENCODER_ENABLED
            if (imu_para.get_data_flag == 0U)
                imu_para.heading_gap_ms = 0U;
            else if (angle_tick != imu_para.last_update_tick)
            {
                const uint32_t gap_ms = (uint32_t)(angle_tick - imu_para.last_update_tick);
                imu_para.heading_gap_ms = (uint16_t)(gap_ms > UINT16_MAX ? UINT16_MAX : gap_ms);
            }
            IMU_heading_publish(angle_tick, imu_para.yaw);
#endif
            imu_para.last_update_tick = angle_tick;
            imu_para.frame_count++;
            imu_para.get_data_flag = 1U;
            imu_para.frame_valid = 1U;
            imu_para.gyro_z_dps = gyro_z_dps;
            imu_para.gyro_z_bias_dps = gyro_z_bias_dps;
            imu_para.temperature_c = imu_temperature_c;
        }
        imu_frame_length = 0U;
        return;
    }

    imu_para.frame_error_count++;
    /* Preserve a possible next header inside the failed frame. */
    for (offset = 1U; offset < IMU_FRAME_LEN; ++offset)
    {
        if (imu_frame[offset] == 0x55U)
        {
            break;
        }
    }
    imu_frame_length = (uint8_t)(IMU_FRAME_LEN - offset);
    memmove(imu_frame, imu_frame + offset, imu_frame_length);
}

/* Called from the main loop only. Circular DMA stays armed during reception. */
void IMU_dma_init(void)
{
    uint32_t irq_state;
    HAL_StatusTypeDef status;

    if (imu_rx_active != 0U)
    {
        return;
    }
    irq_state = __get_PRIMASK();
    __disable_irq();
    imu_frame_length = 0U;
    imu_dma_position = 0U;
    imu_recover_pending = 0U;
    imu_rx_active = 1U;
    status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, imu_dma_data, sizeof(imu_dma_data));
    if (status != HAL_OK)
    {
        imu_rx_active = 0U;
        imu_recover_pending = 1U;
    }
    __set_PRIMASK(irq_state);
}

uint8_t IMU_hw_bias_calibration_start(void)
{
    if (hw_cal_phase != IMU_HW_CAL_PHASE_IDLE || IMU_boot_zero_pending() != 0U) return 0U;
    hw_cal_cancel_requested = 0U;
    hw_cal_phase = IMU_HW_CAL_PHASE_UNLOCK_START;
    hw_cal_phase_tick = HAL_GetTick();
    imu_para.hw_cal_status = IMU_HW_CAL_STARTING;
    return 1U;
}

uint8_t IMU_boot_zero_done(void)
{
    return (uint8_t)(boot_zero_active == 0U && boot_zero_error == IMU_BOOT_ZERO_NO_ERROR);
}

uint8_t IMU_boot_zero_pending(void)
{
    return (uint8_t)(boot_zero_active != 0U || boot_zero_error != IMU_BOOT_ZERO_NO_ERROR);
}

imu_boot_zero_error_t IMU_boot_zero_error(void) { return boot_zero_error; }

static void IMU_boot_zero_service(void)
{
    static const uint8_t reset_z_axis[] = {0xFF, 0xAA, 0x76, 0x00, 0x00};
    uint32_t now = HAL_GetTick();

    if (boot_zero_active == 0U) return;
    if ((uint32_t)(now - boot_zero_started_tick) >= OPS9_IMU_BOOT_ZERO_TIMEOUT_MS)
    {
        /* A timeout must never be mistaken for a successful zero. Preserve
         * the failure until a still-vehicle power cycle restarts the sequence. */
        boot_zero_error = boot_zero_tx_error_seen != 0U && boot_zero_tx_succeeded == 0U ?
            IMU_BOOT_ZERO_TX_ERROR : IMU_BOOT_ZERO_TIMEOUT;
        boot_zero_active = 0U;
        return;
    }
    if (imu_para.frame_valid == 0U) return;
    /* Do not treat an initial zero-valued frame as the reset acknowledgement:
     * the 0x76 command must have been sent first and a newer frame must carry
     * the zero heading. */
    if (boot_zero_tx_succeeded != 0U &&
        imu_para.frame_count != boot_zero_frame_count && imu_para.raw_yaw == 0.0f)
    {
        boot_zero_active = 0U;
        return;
    }
    if (imu_para.frame_count == boot_zero_frame_count ||
        (uint32_t)(now - boot_zero_command_tick) < OPS9_IMU_BOOT_ZERO_RETRY_MS)
        return;
    boot_zero_command_tick = now;
    boot_zero_frame_count = imu_para.frame_count;
    if (HAL_UART_Transmit(&huart1, (uint8_t *)reset_z_axis, sizeof(reset_z_axis), 10U) == HAL_OK)
    {
        boot_zero_tx_succeeded = 1U;
    }
    else
    {
        /* Retry only after the command gap and another fresh angle frame. */
        boot_zero_tx_error_seen = 1U;
    }
}

void IMU_hw_bias_calibration_cancel(void)
{
    if (hw_cal_phase == IMU_HW_CAL_PHASE_IDLE) return;
    /* A failed UART write leaves the state machine at the unsent step.  Allow
     * IMUCANCEL to restart the exit sequence even if cancellation was already
     * requested before that write failed. */
    if (hw_cal_cancel_requested != 0U && imu_para.hw_cal_status != IMU_HW_CAL_TX_ERROR) return;
    hw_cal_cancel_requested = 1U;
    /* Always run the SDK P sequence, including cancellation during startup. */
    hw_cal_phase = IMU_HW_CAL_PHASE_UNLOCK_STOP;
    hw_cal_phase_tick = HAL_GetTick();
    imu_para.hw_cal_status = IMU_HW_CAL_STOPPING;
}

static void IMU_hw_cal_service(void)
{
    static const uint8_t unlock[] = {0xFF, 0xAA, 0x69, 0x88, 0xB5};
    static const uint8_t start_rkmode[] = {0xFF, 0xAA, 0x48, 0x01, 0x00};
    static const uint8_t stop_rkmode[] = {0xFF, 0xAA, 0x48, 0x00, 0x00};
    const uint8_t *command = NULL;
    uint32_t now = HAL_GetTick();

    /* Preserve the failed write for recovery without hammering the UART
     * every main-loop tick. IMUCANCEL explicitly retries the exit sequence. */
    if (imu_para.hw_cal_status == IMU_HW_CAL_TX_ERROR) return;
    switch (hw_cal_phase)
    {
        case IMU_HW_CAL_PHASE_IDLE:
            return;
        case IMU_HW_CAL_PHASE_UNLOCK_START:
            command = unlock;
            break;
        case IMU_HW_CAL_PHASE_SEND_START:
            if ((uint32_t)(now - hw_cal_phase_tick) >= OPS9_IMU_COMMAND_GAP_MS)
                command = start_rkmode;
            break;
        case IMU_HW_CAL_PHASE_WAIT:
            if (hw_cal_cancel_requested != 0U)
            {
                hw_cal_phase = IMU_HW_CAL_PHASE_UNLOCK_STOP;
                hw_cal_phase_tick = now;
                imu_para.hw_cal_status = IMU_HW_CAL_STOPPING;
            }
            else if ((uint32_t)(now - hw_cal_phase_tick) >= OPS9_IMU_HW_BIAS_CAL_MS)
            {
                hw_cal_phase = IMU_HW_CAL_PHASE_UNLOCK_STOP;
                hw_cal_phase_tick = now;
                imu_para.hw_cal_status = IMU_HW_CAL_STOPPING;
            }
            break;
        case IMU_HW_CAL_PHASE_UNLOCK_STOP:
            command = unlock;
            break;
        case IMU_HW_CAL_PHASE_SEND_STOP:
            if ((uint32_t)(now - hw_cal_phase_tick) >= OPS9_IMU_COMMAND_GAP_MS)
                command = stop_rkmode;
            break;
        default:
            hw_cal_phase = IMU_HW_CAL_PHASE_IDLE;
            imu_para.hw_cal_status = IMU_HW_CAL_TX_ERROR;
            return;
    }

    if (command == NULL) return;
    if (HAL_UART_Transmit(&huart1, (uint8_t *)command, 5U, 10U) != HAL_OK)
    {
        /* Keep the failed step pending. START/new IMUCAL stay blocked until
         * IMUCANCEL retries the exit and the stop write succeeds. */
        imu_para.hw_cal_status = IMU_HW_CAL_TX_ERROR;
        return;
    }
    hw_cal_phase_tick = HAL_GetTick();
    if (hw_cal_phase == IMU_HW_CAL_PHASE_UNLOCK_START)
    {
        hw_cal_phase = IMU_HW_CAL_PHASE_SEND_START;
    }
    else if (hw_cal_phase == IMU_HW_CAL_PHASE_SEND_START)
    {
        hw_cal_phase = IMU_HW_CAL_PHASE_WAIT;
        imu_para.hw_cal_status = IMU_HW_CAL_RUNNING;
    }
    else if (hw_cal_phase == IMU_HW_CAL_PHASE_UNLOCK_STOP)
    {
        hw_cal_phase = IMU_HW_CAL_PHASE_SEND_STOP;
    }
    else if (hw_cal_phase == IMU_HW_CAL_PHASE_SEND_STOP)
    {
        uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        /* RKMODE can change the sensor's rate bias; re-seed from the next
         * angle and fresh rate rather than keeping a pre-calibration state. */
        kalman_initialized = 0U;
        gyro_received = 0U;
        hw_cal_phase = IMU_HW_CAL_PHASE_IDLE;
        imu_para.hw_cal_status = hw_cal_cancel_requested != 0U ?
            IMU_HW_CAL_CANCELLED : IMU_HW_CAL_DONE;
        hw_cal_cancel_requested = 0U;
        __set_PRIMASK(irq_state);
    }
}

void IMU_check_task(void)
{
    uint32_t irq_state;
    uint32_t now;

    /* HAL error callbacks request recovery; abort/rearm happens outside IRQ. */
    if (imu_recover_pending != 0U || imu_rx_active == 0U)
    {
        if (HAL_UART_AbortReceive(&huart1) == HAL_OK)
        {
            imu_rx_active = 0U;
            IMU_dma_init();
        }
    }

    irq_state = __get_PRIMASK();
    __disable_irq();
    now = HAL_GetTick();
    imu_para.frame_valid = (uint8_t)(imu_para.get_data_flag != 0U &&
        imu_recover_pending == 0U &&
        (uint32_t)(now - imu_para.last_update_tick) <= OPS9_IMU_TIMEOUT_MS);
    __set_PRIMASK(irq_state);
    IMU_boot_zero_service();
    IMU_hw_cal_service();
}

void IMU_init(void)
{
    IMU_para_t initial = {0};
    imu_para = initial;
    imu_rx_active = 0U;
    imu_recover_pending = 0U;
#if OPS9_ENCODER_ENABLED
    heading_enabled = heading_lost = heading_head = heading_tail = 0U;
#endif
    boot_zero_active = 1U;
    boot_zero_error = IMU_BOOT_ZERO_NO_ERROR;
    boot_zero_tx_succeeded = boot_zero_tx_error_seen = 0U;
    boot_zero_started_tick = HAL_GetTick();
    boot_zero_command_tick = boot_zero_started_tick;
    boot_zero_frame_count = 0U;
    hw_cal_phase = IMU_HW_CAL_PHASE_IDLE;
    hw_cal_cancel_requested = 0U;
    hw_cal_phase_tick = 0U;
    gyro_z_dps = gyro_z_bias_dps = imu_temperature_c = 0.0f;
    gyro_received_tick = 0U;
    gyro_received = 0U;
    kalman_last_tick = 0U;
    kalman_estimate = kalman_covariance = 0.0f;
    kalman_initialized = 0U;
    IMU_dma_init();
    IMU_check_task(); /* Listen for HWT101 output before issuing the boot yaw reset. */
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    uint16_t i;
    if (huart->Instance != USART1 || imu_recover_pending != 0U ||
        Size == 0U || Size > sizeof(imu_dma_data))
    {
        return;
    }
    /* Size is a buffer position, not a fresh packet length. HT/TC/IDLE share it.
     * A repeated position is an already-consumed callback; a full-buffer TC
     * is handled by consuming the complete ring before resetting the cursor. */
    if (Size == imu_dma_position && Size != sizeof(imu_dma_data))
    {
        return;
    }
    if (Size < imu_dma_position)
    {
        for (i = imu_dma_position; i < sizeof(imu_dma_data); ++i)
        {
            IMU_receive_byte(imu_dma_data[i]);
        }
        imu_dma_position = 0U;
    }
    for (i = imu_dma_position; i < Size; ++i)
    {
        IMU_receive_byte(imu_dma_data[i]);
    }
    imu_dma_position = Size;
}

void IMU_uart_error_recover(void)
{
    kalman_initialized = 0U;
    gyro_received = 0U;
    imu_recover_pending = 1U;
    imu_para.get_data_flag = 0U;
    imu_para.frame_valid = 0U;
#if OPS9_ENCODER_ENABLED
    if (heading_enabled != 0U) heading_lost = 1U;
#endif
    imu_para.uart_error_count++;
}

void IMU_get_snapshot(IMU_para_t *snapshot)
{
    uint32_t irq_state;
    if (snapshot == NULL)
    {
        return;
    }
    irq_state = __get_PRIMASK();
    __disable_irq();
    *snapshot = imu_para;
    __set_PRIMASK(irq_state);
}

const volatile IMU_para_t *get_imu_para_point(void)
{
    return &imu_para;
}






































