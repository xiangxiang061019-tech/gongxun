#ifndef OPS9_CONTROL_H
#define OPS9_CONTROL_H
#include "encoder.h"
#include "imu.h"
#include "protocol.h"

void Control_init(uint8_t direction);
void Control_tick(uint32_t now, const wheel_sample_t *wheel, const IMU_para_t *imu);
void Control_zero_pose(int32_t x_cmm, int32_t y_cmm, int32_t yaw_mdeg);
void Control_set_cal(const ops9_cal_t *cal, uint8_t persisted);
const ops9_cal_t *Control_get_cal(void);
void Control_position(ops_position_t *position);
void Control_hold(void);
uint16_t Control_epoch(void);
uint16_t Control_flags(void);
#endif
