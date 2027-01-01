#ifndef OPS_CALIBRATION_H
#define OPS_CALIBRATION_H
#include "protocol.h"
#define CAL_PAGE_A 0x0800F800UL
#define CAL_PAGE_B 0x0800FC00UL
#define CAL_PAGE_SIZE 1024U

uint8_t Cal_valid(const ops9_cal_t *cal);
uint8_t Cal_load(ops9_cal_t *cal);
/* Called only after the stationary interlock in the command dispatcher. */
uint8_t Cal_store(const ops9_cal_t *cal);
#endif
