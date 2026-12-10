#ifndef CHASSIS_KINEMATICS_H
#define CHASSIS_KINEMATICS_H

#include <math.h>
#include <stdint.h>
#include "config/config_app.h"

typedef struct { float axis[3], wheel[4]; } chassis_gains_t;
static const chassis_gains_t chassis_gains = {
    {CHASSIS_GAIN_FORWARD, CHASSIS_GAIN_LEFT, CHASSIS_GAIN_YAW},
    {CHASSIS_GAIN_FL, CHASSIS_GAIN_FR, CHASSIS_GAIN_RR, CHASSIS_GAIN_RL}
};

static inline uint8_t chassis_x_wheel_speed(const chassis_gains_t *g, float vx, float vy, float yaw_deg_s,
                                            int16_t rpm_x10[4])
{
    static const int sign[4] = {CHASSIS_DIR_SIGN_0, CHASSIS_DIR_SIGN_1, CHASSIS_DIR_SIGN_2, CHASSIS_DIR_SIGN_3};
    const float rpm_conversion = 600.0f / (6.28318530718f * CHASSIS_WHEEL_RADIUS_MM);
    const float limit = CHASSIS_WHEEL_LIMIT_RPM * 10.0f;
    float wheel[4], peak = 0.0f;
    float turn = yaw_deg_s * g->axis[2] * 0.01745329252f * (CHASSIS_HALF_LENGTH_MM + CHASSIS_HALF_WIDTH_MM);
    vx *= g->axis[0];
    vy *= g->axis[1];
    wheel[0] = vx - vy - turn;
    wheel[1] = vx + vy + turn;
    wheel[2] = vx - vy + turn;
    wheel[3] = vx + vy - turn;
    for (unsigned i = 0; i < 4U; ++i) {
        wheel[i] *= g->wheel[i] * rpm_conversion * (float)sign[i];
        if (!isfinite(wheel[i])) return 0U;
        peak = fmaxf(peak, fabsf(wheel[i]));
    }
    float scale = peak > limit ? limit / peak : 1.0f;
    for (unsigned i = 0; i < 4U; ++i) rpm_x10[i] = (int16_t)lroundf(wheel[i] * scale);
    return 1U;
}

#endif
