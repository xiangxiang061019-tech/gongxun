#ifndef OPS9_APP_CONFIG_H
#define OPS9_APP_CONFIG_H

/* Physical conventions are those of R2. Only the wire format has changed. */
#define OPS9_PI                      3.14159265358979323846f
#define OPS9_RAD_PER_DEG             (OPS9_PI / 180.0f)
#define OPS9_DEG_PER_RAD             (180.0f / OPS9_PI)
#define OPS9_DEFAULT_DIRECTION       2U
#define OPS9_ENCODER_PULSES          1024.0f
#define OPS9_WHEEL_RADIUS_M          0.029f
#define OPS9_ENCODER0_ALPHA_RAD      (OPS9_PI / 4.0f)
#define OPS9_ENCODER1_ALPHA_RAD      (3.0f * OPS9_PI / 4.0f)
#define OPS9_POSE_DET_MIN            0.001f

#define OPS9_TX_PERIOD_MS            10U
#define OPS9_IMU_DMA_SIZE            64U
#define OPS9_LINK_DMA_SIZE           128U
#define OPS9_IMU_TIMEOUT_MS          500U
#define OPS9_ODOM_MAX_YAW_GAP_MS     200U
#define OPS9_BRIDGE_MS               350U
#define OPS9_DEGRADED_MS             120U
#define OPS9_IMU_COMMAND_GAP_MS      20U
#define OPS9_IMU_HW_BIAS_CAL_MS      20000U
#define OPS9_IMU_GYRO_RATE_DPS       2000.0f

/* SI covariance units 1e-14, independent rate variance units 1e-8.
 * Written as integers to make the reciprocal preconditions C11 ICEs. */
#define OPS9_Q_THETA_MS             6850U   /* 6.85e-8 rad^2/s */
#define OPS9_Q_BIAS_MS              487U    /* 4.87e-9 rad^2/s^3 */
#define OPS9_R_ZUPT                 27400000U
#define OPS9_P0_THETA               10000000U
#define OPS9_P0_BIAS                305000000U
#define OPS9_Q_GYRO_MS              1U
#define OPS9_R_GZ                   4000000U
#define OPS9_ZUPT_ENTER_MS          500U
#define OPS9_ZUPT_SETTLE_MS         200U
#define OPS9_ZUPT_ENTER_DPS         0.25f
#define OPS9_ZUPT_EXIT_DPS          0.40f
#define OPS9_ZUPT_PP_DPS            0.20f
#define OPS9_ZUPT_INNOV_RAD         (0.5f * OPS9_RAD_PER_DEG)
#define OPS9_B53_MAX_RAD_S          (0.25f * OPS9_RAD_PER_DEG)
#define OPS9_B52_MAX_DPS            0.50f
#endif
