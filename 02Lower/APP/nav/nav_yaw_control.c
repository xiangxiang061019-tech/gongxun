#include "nav/nav_yaw_control.h"
#include "config/config_app.h"

#include <math.h>
#include <string.h>

#ifdef TEST_RK_DMA_QUEUE
static nav_yaw_control_debug_t debug_state;

void nav_yaw_control_debug(const nav_yaw_control_t *control,
                           nav_yaw_control_debug_t *out)
{
    (void)control;
    *out = debug_state;
}
#endif

static float clampf(float value, float limit)
{
    return fmaxf(-limit, fminf(limit, value));
}

static float wrapf(float angle)
{
    float wrapped = fmodf(angle + 180.0f, 360.0f);
    return (wrapped < 0.0f ? wrapped + 360.0f : wrapped) - 180.0f;
}

void nav_yaw_control_reset(nav_yaw_control_t *control, float target)
{
    memset(control, 0, sizeof(*control));
    control->target = wrapf(target);
}

float nav_yaw_control_step(nav_yaw_control_t *control, float yaw_deg,
                           float rate_dps, uint32_t pose_ms,
                           uint32_t rate_ms, float dt)
{
    if (!(dt > 0.0f && dt <= 0.10f)) return 0.0f;

    float measured_rate = 0.0f;
    uint8_t have_rate = 0U;
    if (rate_ms != 0U && isfinite(rate_dps)) {
        measured_rate = 0.35f * control->measured_rate + 0.65f * rate_dps;
        have_rate = 1U;
    } else if (control->have_pose_stamp && pose_ms != control->last_pose_stamp) {
        float sample_s =
            (float)(uint32_t)(pose_ms - control->last_pose_stamp) * 0.001f;
        if (sample_s >= 0.005f && sample_s <= 0.10f) {
            measured_rate = wrapf(yaw_deg - control->last_yaw) / sample_s;
            have_rate = 1U;
        }
    }
    if (have_rate) control->measured_rate = measured_rate;
    else if (control->have_rate) measured_rate = control->measured_rate;

    float error = wrapf(control->target - yaw_deg);
    float p_term = NAV_YAW_PID_KP * error;
    float d_term = have_rate ? -NAV_YAW_PID_KD * measured_rate : 0.0f;

    if (fabsf(error) <= NAV_YAW_DEADBAND_DEG &&
        (!have_rate || fabsf(measured_rate) <= NAV_YAW_SETTLE_RATE_DPS)) {
        control->integral = 0.0f;
        control->last_command = 0.0f;
        control->last_yaw = yaw_deg;
        control->last_pose_stamp = pose_ms;
        control->have_pose_stamp = 1U;
        control->have_rate = have_rate;
#ifdef TEST_RK_DMA_QUEUE
        debug_state = (nav_yaw_control_debug_t){
            control->target, yaw_deg, error, measured_rate, 0.0f,
            p_term, 0.0f, d_term
        };
#endif
        return 0.0f;
    }

    if (fabsf(error) <= NAV_YAW_PID_I_ZONE_DEG) {
        control->integral = clampf(
            control->integral + error * dt,
            NAV_YAW_PID_I_LIMIT_DEG
        );
    } else {
        control->integral *= 0.90f;
    }
    float i_term = NAV_YAW_PID_KI * control->integral;
    float command = p_term + i_term + d_term;

    /* Conditional integration prevents wind-up when the command is limited. */
    if (fabsf(command) > NAV_MAX_YAW_DEG_S &&
        command * error > 0.0f) {
        control->integral -= error * dt;
        i_term = NAV_YAW_PID_KI * control->integral;
        command = p_term + i_term + d_term;
    }
    command = clampf(command, NAV_MAX_YAW_DEG_S);
    float maximum_change = NAV_YAW_CMD_ACCEL_DPS2 * dt;
    command = control->last_command +
              clampf(command - control->last_command, maximum_change);

    control->last_command = command;
    control->last_yaw = yaw_deg;
    control->last_pose_stamp = pose_ms;
    control->have_pose_stamp = 1U;
    control->have_rate = have_rate;
#ifdef TEST_RK_DMA_QUEUE
    debug_state = (nav_yaw_control_debug_t){
        control->target, yaw_deg, error, measured_rate, command,
        p_term, i_term, d_term
    };
#endif
    return command;
}

void nav_yaw_rate_control_reset(nav_yaw_rate_control_t *control)
{
    memset(control, 0, sizeof(*control));
}

float nav_yaw_rate_control_step(nav_yaw_rate_control_t *control,
                                float target_dps, float measured_dps,
                                float dt, uint8_t measured_valid)
{
    if (!(dt > 0.0f && dt <= 0.10f)) return 0.0f;
    if (!isfinite(target_dps) || !isfinite(measured_dps)) {
        nav_yaw_rate_control_reset(control);
        return 0.0f;
    }
    if (target_dps == 0.0f) {
        control->integral = 0.0f;
        control->last_output = 0.0f;
        return 0.0f;
    }

    float error = measured_valid ? target_dps - measured_dps : 0.0f;
    if (measured_valid && fabsf(error) <= NAV_YAW_RATE_DEADBAND_DPS) {
        control->integral *= 0.92f;
    } else if (measured_valid &&
               fabsf(error) <= NAV_YAW_RATE_I_ZONE_DPS) {
        control->integral = clampf(
            control->integral + error * dt,
            NAV_YAW_RATE_I_LIMIT_DEG
        );
    } else {
        control->integral *= 0.92f;
    }

    float feedforward = NAV_YAW_RATE_FF * target_dps;
    float correction = measured_valid
        ? NAV_YAW_RATE_KP * error + NAV_YAW_RATE_KI * control->integral
        : 0.0f;
    float output = feedforward + correction;

    if (fabsf(output) > NAV_MAX_YAW_DEG_S &&
        output * target_dps > 0.0f) {
        if (measured_valid) control->integral -= error * dt;
        output = feedforward + (measured_valid
            ? NAV_YAW_RATE_KP * error + NAV_YAW_RATE_KI * control->integral
            : 0.0f);
    }
    output = clampf(output, NAV_MAX_YAW_DEG_S);
    float maximum_change = NAV_YAW_CMD_ACCEL_DPS2 * dt;
    output = control->last_output +
             clampf(output - control->last_output, maximum_change);
    control->last_output = output;
    control->active = 1U;
    return output;
}
