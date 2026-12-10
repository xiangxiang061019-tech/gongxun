#ifndef WHEEL_PID_H
#define WHEEL_PID_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float previous_measurement;
    float integral_limit;
    float correction_limit;
    uint32_t previous_ms;
    uint8_t have_previous;
} wheel_pid_t;

static inline float wheel_pid_clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

static inline void wheel_pid_init(wheel_pid_t *pid, float kp, float ki, float kd,
                                  float integral_limit, float correction_limit)
{
    if (pid == NULL) return;
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->previous_measurement = 0.0f;
    pid->integral_limit = integral_limit;
    pid->correction_limit = correction_limit;
    pid->previous_ms = 0U;
    pid->have_previous = 0U;
}

static inline void wheel_pid_reset(wheel_pid_t *pid)
{
    if (pid == NULL) return;
    pid->integral = 0.0f;
    pid->previous_measurement = 0.0f;
    pid->previous_ms = 0U;
    pid->have_previous = 0U;
}

/* Returns the wheel-speed command sent to the drive.  The drive's native
 * velocity loop remains the fast inner loop; this PID corrects repeatable
 * load/sign/scale error and deliberately has a small authority. */
static inline float wheel_pid_update(wheel_pid_t *pid, float target_rpm,
                                     float measured_rpm, uint32_t now_ms)
{
    if (pid == NULL) return target_rpm;

    float dt = 0.0f;
    if (pid->have_previous && now_ms > pid->previous_ms) {
        dt = (float)(now_ms - pid->previous_ms) * 0.001f;
        if (dt > 0.20f) dt = 0.0f;
    }

    float error = target_rpm - measured_rpm;
    if (dt > 0.0f) {
        pid->integral += pid->ki * error * dt;
        pid->integral = wheel_pid_clamp(pid->integral, pid->integral_limit);
    }

    float derivative = 0.0f;
    if (pid->have_previous && dt > 0.0f) {
        derivative = -(measured_rpm - pid->previous_measurement) / dt;
    }

    float correction = pid->kp * error + pid->integral + pid->kd * derivative;
    correction = wheel_pid_clamp(correction, pid->correction_limit);
    pid->previous_measurement = measured_rpm;
    pid->previous_ms = now_ms;
    pid->have_previous = 1U;
    return target_rpm + correction;
}

#endif
