#ifndef _CONTROL_H
#define _CONTROL_H

#include "imu.h"
#include "encoder.h"


typedef struct
{
	float len;
	float angle;
	float rate;
	float speed;
}wheel_para_t;

typedef struct
{
	float x;
	float y;
	float z;
}chassis_geometry_t;


typedef struct
{
	const volatile IMU_para_t 		*control_imu_point;
	const encoder_para_t 	*control_encoder_point[2];
	
	wheel_para_t	wheel_para[2];
	chassis_geometry_t	chassis_pos;
	chassis_geometry_t	chassis_line;
    uint8_t pose_valid;
    uint32_t imu_invalid_samples;
    uint32_t pose_tick_ms; /* Time of the integrated pose, not the TX time. */
}control_para_t;

void Control_init(void);
uint8_t Control_start(const IMU_para_t *imu);
void Control_stop(void);
void Control_task(uint8_t direction);
const control_para_t *get_control_para_point(void);

#endif
