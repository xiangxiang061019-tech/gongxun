#ifndef OPS_IMU_H
#define OPS_IMU_H
#include <stdint.h>

typedef struct {
    float yaw;           /* wrapped, corrected 0x53 [rad] */
    float gyro_z_dps;
    float gyro_z_bias_dps;
    float b_53;          /* [rad/s] */
    uint32_t last_update_tick, gyro_tick;
    uint32_t frame_count, frame_error_count, zupt_updates;
    uint16_t heading_gap_ms, age_ms;
    uint8_t frame_valid, gyro_valid, zupt, fresh, busy;
    uint8_t rate_available; /* Last good 0x52 remains usable for bounded prediction on RX error. */
    uint8_t still_pp;       /* Wheel and gyro range gate for calibration, independent of DC bias. */
} IMU_para_t;

/* Only foreground code mutates the snapshot and drift state. */
void IMU_init(void);
const IMU_para_t *IMU_tick(uint32_t now, uint8_t quiet);
void IMU_discard_rx(void);
void IMU_cal_begin(uint32_t now);
void IMU_tx_complete(uint8_t ok);
#endif
