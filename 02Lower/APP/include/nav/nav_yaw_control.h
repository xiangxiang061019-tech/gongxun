#ifndef NAV_YAW_CONTROL_H
#define NAV_YAW_CONTROL_H

#include <stdint.h>

typedef struct {
    float target;
    float integral;
    float last_command;
    float last_yaw;
    float measured_rate;
    uint32_t last_pose_stamp;
    uint8_t have_pose_stamp;
    uint8_t have_rate;
} nav_yaw_control_t;

typedef struct {
    float integral;
    float last_output;
    uint8_t active;
} nav_yaw_rate_control_t;

#ifdef TEST_RK_DMA_QUEUE
typedef struct {
    float target, yaw, error, rate, command;
    float p_term, i_term, d_term;
} nav_yaw_control_debug_t;
#endif

void nav_yaw_control_reset(nav_yaw_control_t *control, float target);
float nav_yaw_control_step(nav_yaw_control_t *control, float yaw_deg,
                           float rate_dps, uint32_t pose_ms,
                           uint32_t rate_ms, float dt);
void nav_yaw_rate_control_reset(nav_yaw_rate_control_t *control);
float nav_yaw_rate_control_step(nav_yaw_rate_control_t *control,
                                float target_dps, float measured_dps,
                                float dt, uint8_t measured_valid);
#ifdef TEST_RK_DMA_QUEUE
void nav_yaw_control_debug(const nav_yaw_control_t *control,
                           nav_yaw_control_debug_t *out);
#endif

#endif
