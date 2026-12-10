#ifndef OPS9_APP_CONFIG_H
#define OPS9_APP_CONFIG_H

/* 0 = IMU only, 1 = two-wheel odometry.  This build is configured for the
 * connected two-wheel measurement module; set to 0 only for IMU-only tests.
 * A compiler definition may override the default for testing both modes. */
#ifndef OPS9_ENCODER_ENABLED
#define OPS9_ENCODER_ENABLED        1U
#endif
#if (OPS9_ENCODER_ENABLED != 0) && (OPS9_ENCODER_ENABLED != 1)
#error "OPS9_ENCODER_ENABLED must be 0 or 1"
#endif

/* 1: readable ASCII lines (mm/degrees); 0: legacy 14-byte binary (m/radians).
 * Receiver must select the matching protocol. Text and binary commands accepted. */
#ifndef OPS9_TX_ASCII
#define OPS9_TX_ASCII               1U
#endif
#if (OPS9_TX_ASCII != 0) && (OPS9_TX_ASCII != 1)
#error "OPS9_TX_ASCII must be 0 or 1"
#endif

/* Existing hardware and wire conventions; do not change without calibration. */
#define OPS9_PI                    3.14159265358979323846f
#define OPS9_TASK_PERIOD_MS        1U
#define OPS9_DEFAULT_DIRECTION     2U
#define OPS9_ENCODER_PULSES        1024.0f
#define OPS9_WHEEL_RADIUS_M        0.029f

/*
 * Odometry geometry.  X/Y are reported for the intersection of the two
 * rolling measurement lines.  The current vehicle calibration uses encoder
 * 0 at +45 degrees and encoder 1 at +135 degrees from vehicle +X.
 *
 * If X/Y is later moved away from that intersection, set each rotation
 * coefficient to x_i*sin(alpha_i) - y_i*cos(alpha_i), in metres.  It is the
 * signed wheel displacement produced by one radian of chassis rotation.
 */
/* Current vehicle mounting: orthogonal measurement directions rotated 45
 * degrees from vehicle +X. Encoder 0 is +45 degrees; encoder 1 is +135
 * degrees. Add 180 degrees to either angle if its DIR polarity is reversed. */
#define OPS9_ENCODER0_ALPHA_RAD       (OPS9_PI / 4.0f)
#define OPS9_ENCODER1_ALPHA_RAD       (3.0f * OPS9_PI / 4.0f)
#define OPS9_ENCODER0_ROT_COEFF_M     0.0f
#define OPS9_ENCODER1_ROT_COEFF_M     0.0f
#define OPS9_POSE_DET_MIN             0.001f
#ifndef OPS9_TX_PERIOD_MS
#define OPS9_TX_PERIOD_MS          20U /* Default 50 Hz; control remains 1 ms. */
#endif
#if OPS9_TX_PERIOD_MS < 10U
#error "TX period must be at least 10 ms at 115200 baud"
#endif
#define OPS9_TX_TIMEOUT_MS         100U
#define OPS9_TEXT_COMMAND_TIMEOUT_MS 1000U
#define OPS9_COMMAND_TIMEOUT_MS    20U
#define OPS9_IMU_TIMEOUT_MS        500U
#define OPS9_IMU_DMA_SIZE          64U

/* Encoder and 0x53 arrival times use the same millisecond clock.
 * Limit interpolation gaps to 200 ms: 10 Hz angles have a 100 ms period.
 * Slower settings should not be used for closed-loop driving. */
#ifndef OPS9_ODOM_MAX_YAW_GAP_MS
#define OPS9_ODOM_MAX_YAW_GAP_MS    200U
#endif
#if OPS9_ODOM_MAX_YAW_GAP_MS < 10U || OPS9_ODOM_MAX_YAW_GAP_MS > OPS9_IMU_TIMEOUT_MS
#error "Invalid odometry yaw gap"
#endif
/* Bound replay work per foreground pass, even after a long IMU interval. */
#define OPS9_ODOM_STEPS_PER_TASK    12U
/* HWT101 static gyro/accelerometer calibration is performed while the
 * vehicle is completely still.  The command gap gives the sensor time to
 * consume each 5-byte register write without blocking the main loop. */
#define OPS9_IMU_COMMAND_GAP_MS    20U
#define OPS9_IMU_BOOT_ZERO_RETRY_MS 20U
#define OPS9_IMU_BOOT_ZERO_TIMEOUT_MS 15000U
#define OPS9_IMU_GYRO_RATE_DPS     2000.0f
#define OPS9_IMU_HW_BIAS_CAL_MS    20000U

/* Optional residual Z-rate bias calibration.  HWT101 performs its own
 * power-on/RKMODE calibration; these values are deliberately zero until a
 * temperature sweep has been measured for the installed unit. */
#ifndef OPS9_IMU_GYRO_BIAS_DPS
#define OPS9_IMU_GYRO_BIAS_DPS     0.0f
#endif
#ifndef OPS9_IMU_GYRO_TEMP_REF_C
#define OPS9_IMU_GYRO_TEMP_REF_C   25.0f
#endif
#ifndef OPS9_IMU_GYRO_TEMP_SLOPE_DPS_PER_C
#define OPS9_IMU_GYRO_TEMP_SLOPE_DPS_PER_C 0.0f
#endif

/* Adaptive heading filter tuning.  Q grows with the measured turn rate;
 * R is the HWT101 angle-frame noise in radians squared. */
#ifndef OPS9_IMU_KALMAN_Q_BASE
#define OPS9_IMU_KALMAN_Q_BASE     0.0005f
#endif
#ifndef OPS9_IMU_KALMAN_Q_RATE
#define OPS9_IMU_KALMAN_Q_RATE     0.01f
#endif
#ifndef OPS9_IMU_KALMAN_R_BASE
#define OPS9_IMU_KALMAN_R_BASE     0.008f
#endif
#ifndef OPS9_IMU_KALMAN_R_RATE
#define OPS9_IMU_KALMAN_R_RATE     0.02f
#endif

#endif

