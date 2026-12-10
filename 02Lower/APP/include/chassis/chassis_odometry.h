#ifndef CHASSIS_ODOMETRY_H
#define CHASSIS_ODOMETRY_H

#include "ops/ops_link.h"
#include "rk/rk_link.h"

/* These functions are owned by the chassis task. */
void chassis_odom_apply(ops_pose_t *pose, uint32_t now);
void chassis_odom_status(rk_chassis_status_t *status);

#endif
