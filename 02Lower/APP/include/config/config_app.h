#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define RK_UART_BAUDRATE 460800U
#define OPS_UART_BAUDRATE 460800U
#ifndef MOTOR_BUS_UART_BAUDRATE
#define MOTOR_BUS_UART_BAUDRATE 512000U /* 可切 921600U */
#endif
#define MOTOR_BUS_FRAME_GAP_US 450U
#define MOTOR_BUS_ARM_GAP_US   450U
#define MOTOR_BUS_TX_QUEUE_LENGTH        32U
#define MOTOR_BUS_TX_TIMEOUT_MS          10U
#define MOTOR_BUS_MOTION_MAX_AGE_MS      100U
#define MOTOR_BUS_FEEDBACK_ENABLE         1U
#define MOTOR_BUS_QUERY_PERIOD_MS         2U
#define MOTOR_BUS_DRIVE_QUERY_MS          1U
#define MOTOR_BUS_RPM_POLL_MS            10U
#define MOTOR_BUS_REPLY_TIMEOUT_MS        5U
#define MOTOR_BUS_OFFLINE_MISS_LIMIT       3U
#define MOTOR_BUS_OFFLINE_BACKOFF_MS    1000U
#define MOTOR_BUS_RX_DMA_SIZE           128U
#define MOTOR_BUS_X42S_MAX_RPM           3000U
#define MOTOR_BUS_X42S_CTRL_MODE            1U
#define RK_LINK_TIMEOUT_MS               200U
#define RK_FRAME_TIMEOUT_MS              50U
#define CHASSIS_TASK_PERIOD_MS            10U
#define CHASSIS_MOTOR_COUNT              4U
#define CHASSIS_MOTOR_ADDR_0             1U
#define CHASSIS_MOTOR_ADDR_1             2U
#define CHASSIS_MOTOR_ADDR_2             4U
#define CHASSIS_MOTOR_ADDR_3             3U
#define START_BUTTON_PORT              GPIOD
#define START_BUTTON_PIN               GPIO_PIN_1
#define START_BUTTON_DEBOUNCE_MS       30U
#define START_BUTTON_LONG_MS           2000U
#define MOTOR_BUS_CONTROL_ACK_MS      12U
#define MOTOR_BUS_X42S_SYNC_GAP_MS     2U
#define MOTOR_BUS_SYNC_GUARD_US        2200U
#define MOTOR_BUS_X42S_SYNC_ACK_ADDR   1U

/* All internal body twists use m/s, m/s, rad/s. FL FR RR RL. */
#define CHASSIS_EFFECTIVE_ARM_MM 224.6f
#define CHASSIS_SLIDE_RATIO 1.45f
#define CHASSIS_WHEEL_RADIUS_MM 37.5f
#define CHASSIS_WHEEL_MPS_PER_X10 (6.28318531f*CHASSIS_WHEEL_RADIUS_MM/600000.f)
#define CHASSIS_CG_YAW_AX 0.007f
#define CHASSIS_CG_YAW_AY -0.005f
#define CHASSIS_CG_SIDE_AX 0.0015f
#define CHASSIS_WHEEL_LIMIT_RPM        280U
#define CHASSIS_WHEEL_RAMP_RPM_S       540U
#define CHASSIS_WHEEL_UPDATE_MS        10U
#define CHASSIS_DIR_SIGN_0               1
#define CHASSIS_DIR_SIGN_1              -1
#define CHASSIS_DIR_SIGN_2               1
#define CHASSIS_DIR_SIGN_3               1
#define CHASSIS_FEEDBACK_SIGN_0          1
#define CHASSIS_FEEDBACK_SIGN_1          1
#define CHASSIS_FEEDBACK_SIGN_2         -1
#define CHASSIS_FEEDBACK_SIGN_3          1
#ifndef SAFETY_IWDG_ENABLE
#define SAFETY_IWDG_ENABLE 1U
#endif
#define SAFETY_CHECK_MS 100U
#define SAFETY_BEAT_CONFIRM_CHECKS 3U
#define SAFETY_MOTOR_FEEDBACK_TIMEOUT_MS 500U
#define SAFETY_BEAT_TIMEOUT_MS              500U

#define SERVO_POLL_PERIOD_MS 2U
#define SERVO_ENABLE                      1U
#define SERVO_ID                          1U
#define SERVO_TRAY_ID                     2U
#define SERVO_BAUDRATE                1000000U
#define SERVO_GRASP_GAP_RAW               16U
#define SERVO_GRASP_LOAD                  48U
#define SERVO_GRASP_CURRENT_MA           100U
#define SERVO_CAL_MIN_DELTA_RAW            16U

/* X42S axes. Soft zero offsets only change on explicit referencing. */
#define ARM_R_SAFE_Z_MIN_MM 100.0f
#define ARM_Z_MOTOR_ADDR                  5U
#define ARM_Z_DIR_SIGN                      1
#define ARM_Z_MM_PER_REV                 40.0f
#define ARM_Z_MIN_MM                      0.0f
#define ARM_Z_MAX_MM                    144.7f
#define ARM_Z_SPEED_MM_S                120.0f
#define ARM_Z_ACCEL_MM_S2               320.0f
#define ARM_X_MOTOR_ADDR                  6U
#define ARM_X_DIR_SIGN                      1
#define ARM_X_MM_PER_REV                 40.0f
#define ARM_X_MIN_MM                      0.0f
#define ARM_X_MAX_MM                    77.4f
#define ARM_X_SPEED_MM_S                120.0f
#define ARM_X_ACCEL_MM_S2               160.0f
#define ARM_R_MOTOR_ADDR                  7U
#define ARM_R_DIR_SIGN                      1
#define ARM_R_DEG_PER_REV               120.0f
#define ARM_R_MIN_DEG                  -180.0f
#define ARM_R_MAX_DEG                   360.0f
#define ARM_R_SPEED_DEG_S               120.0f
#define ARM_R_ACCEL_DEG_S2              100.0f
#define ARM_MOVE_TIMEOUT_MS              8000U
#define ARM_POSITION_POLL_MS              100U
#define ARM_FEED_TIMEOUT_MS             110U
#define ARM_Z_SEEK_RPM                    30
#define ARM_Z_SEEK_ACCEL_RPM_S           120U
#define ARM_Z_SEEK_SAMPLE_MS              30U
#define ARM_Z_CONFIRM_SAMPLE_MS           15U
#define ARM_Z_SEEK_TIMEOUT_MS          15000U
#define ARM_Z_SEEK_RAMP_MS               250U
#define ARM_Z_SEEK_CONTACT_MS             60U
#define ARM_Z_CONTACT_FALLBACK_MS        120U
#define ARM_Z_SEEK_CURRENT_MA           1100U
#define ARM_Z_SEEK_DELTA_MA              250U
#define ARM_Z_SEEK_MAX_MA               1600U
#define ARM_Z_CRASH_CURRENT_MA          2200U
#define ARM_Z_CRASH_DELTA_MA            1350U
#define ARM_LIFT_CLEAR_MM                 5.0f
#define ARM_R_BACKLASH_DEG                0.0f
#define ARM_USE_DOB                       1U
#define ARM_Z_SEEK_SETTLE_MS             150U
#define ARM_Z_SEEK_BACKOFF_MS           2000U
#define ARM_Z_HOMING_SLOW_MM_S 3.f
#define ARM_Z_HOMING_DIR_SIGN               1
#define ARM_Z_ZERO_OFFSET_MM              1.5f
#define ARM_X_HOMING_DIR_SIGN              -1
#define ARM_X_ZERO_OFFSET_MM              1.5f
#define ARM_X_HOME_COLLISION_RPM          30U
#define ARM_X_HOME_COLLISION_TIMEOUT_MS 10000U
#define ARM_X_HOME_COLLISION_SL_RPM      300U
#define ARM_X_HOME_COLLISION_SL_MA       450U
#define ARM_X_HOME_COLLISION_SL_MS        60U

#endif
