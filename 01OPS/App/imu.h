#ifndef _IMU_H
#define _IMU_H

#include "stm32f1xx_hal.h"
#include "app_config.h"
#ifndef PI
#define PI OPS9_PI
#endif
#define IMU_FRAME_LEN 11U

typedef enum
{
    IMU_HW_CAL_IDLE = 0,
    IMU_HW_CAL_STARTING,
    IMU_HW_CAL_RUNNING,
    IMU_HW_CAL_STOPPING,
    IMU_HW_CAL_DONE,
    IMU_HW_CAL_CANCELLED,
    IMU_HW_CAL_TX_ERROR
} imu_hw_cal_status_t;

typedef enum
{
    IMU_BOOT_ZERO_NO_ERROR = 0,
    IMU_BOOT_ZERO_TX_ERROR,
    IMU_BOOT_ZERO_TIMEOUT
} imu_boot_zero_error_t;

typedef struct
{
    uint8_t get_data_flag; /* At least one accepted angle frame in this session. */
    uint8_t frame_valid;   /* Accepted angle is fresh and UART is healthy. */
    float yaw;            /* Filtered wrapped heading, radians. */
    float raw_yaw;        /* Last 0x53 heading measurement, radians. */
    float gyro_z_dps;     /* 0x52 Z angular rate, degrees/s. */
    float gyro_z_bias_dps;/* Configured residual bias + temperature correction, degrees/s. */
    float temperature_c;  /* Temperature if supplied by sensor frame. */
    float yaw_variance;   /* Adaptive Kalman covariance. */
    imu_hw_cal_status_t hw_cal_status;
    uint32_t last_update_tick;
    uint32_t frame_count;
    uint32_t frame_error_count;
    uint32_t uart_error_count;
#if OPS9_ENCODER_ENABLED
    uint16_t heading_gap_ms; /* Previous distinct angle tick interval, saturated. */
#endif
} IMU_para_t;

#if OPS9_ENCODER_ENABLED
typedef struct
{
    uint32_t tick_ms; /* MCU receive time of the validated angle frame. */
    float yaw_rad;
} imu_heading_sample_t;

typedef enum
{
    IMU_HEADING_EMPTY = 0,
    IMU_HEADING_SAMPLE,
    IMU_HEADING_LOST
} imu_heading_result_t;

/* The UART/DMA callbacks publish; only the foreground consumes. A lost
 * sample stream remains invalid until a new START begins it. */
uint8_t IMU_heading_begin(imu_heading_sample_t *anchor);
void IMU_heading_end(void);
uint8_t IMU_heading_healthy(void);
imu_heading_result_t IMU_heading_take(imu_heading_sample_t *sample);
#endif

const volatile IMU_para_t *get_imu_para_point(void);
void IMU_get_snapshot(IMU_para_t *snapshot);
void IMU_dma_init(void);
uint8_t IMU_hw_bias_calibration_start(void);
/* Also retries unlock/0x48=0 after a calibration UART TX_ERROR. A failed
 * write leaves the calibration pending until this exit sequence succeeds. */
void IMU_hw_bias_calibration_cancel(void);
/* A fresh zero heading completes power-on 0x76 reset. Failed/timed-out reset
 * remains pending and never permits READY; restart while still to retry. */
uint8_t IMU_boot_zero_done(void);
uint8_t IMU_boot_zero_pending(void);
imu_boot_zero_error_t IMU_boot_zero_error(void);
void IMU_check_task(void);
void IMU_init(void);
void IMU_uart_error_recover(void);

#endif



