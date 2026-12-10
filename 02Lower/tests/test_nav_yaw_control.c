#include "config/config_app.h"
#include "nav/nav_yaw_control.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define STEP_MS 20U
#define RUN_MS 5000U
#define PLANT_GAIN 1.286f

static float wrap_deg(float angle)
{
    angle = fmodf(angle + 180.0f, 360.0f);
    return (angle < 0.0f ? angle + 360.0f : angle) - 180.0f;
}

static void test_angle_pid(float target)
{
    nav_yaw_control_t control;
    float command_ms[RUN_MS + 1U];
    float yaw_samples[RUN_MS + 1U];
    float yaw = 0.0f;
    float previous = 0.0f;
    uint32_t settled_at = RUN_MS;
    float overshoot = 0.0f;

    memset(command_ms, 0, sizeof(command_ms));
    memset(yaw_samples, 0, sizeof(yaw_samples));
    nav_yaw_control_reset(&control, target);
    for (uint32_t now = 0U; now < RUN_MS; now += STEP_MS) {
        uint32_t pose_ms = now > STEP_MS ? now - STEP_MS : 0U;
        uint32_t previous_ms = pose_ms > STEP_MS ? pose_ms - STEP_MS : 0U;
        float measured = roundf(yaw_samples[pose_ms] * 10.0f) * 0.1f;
        float previous_yaw =
            roundf(yaw_samples[previous_ms] * 10.0f) * 0.1f;
        float rate = pose_ms
            ? wrap_deg(measured - previous_yaw) * 1000.0f / STEP_MS
            : 0.0f;
        float command = nav_yaw_control_step(
            &control, measured, rate, pose_ms, pose_ms, STEP_MS * 0.001f
        );
        assert(fabsf(command) <= NAV_MAX_YAW_DEG_S + 0.01f);
        if (now != 0U) {
            assert(fabsf(command - previous) <=
                   NAV_YAW_CMD_ACCEL_DPS2 * STEP_MS * 0.001f + 0.02f);
        }
        previous = command;
        for (uint32_t ms = 0U; ms < STEP_MS; ++ms)
            command_ms[now + ms] = command;
        for (uint32_t ms = 0U; ms < STEP_MS; ++ms) {
            uint32_t tick = now + ms;
            uint32_t delayed = tick > NAV_YAW_MODEL_DELAY_MS
                ? tick - NAV_YAW_MODEL_DELAY_MS : 0U;
            yaw += PLANT_GAIN * command_ms[delayed] * 0.001f;
            yaw_samples[tick] = yaw;
            float error = wrap_deg(yaw - target);
            overshoot = fmaxf(overshoot,
                              target >= 0.0f ? error : -error);
            if (fabsf(error) > 0.3f) settled_at = tick + 1U;
        }
    }
    printf("angle target %.1f: yaw=%.3f overshoot=%.3f settle=%.3f s\n",
           target, yaw, overshoot, settled_at * 0.001f);
    assert(fabsf(wrap_deg(yaw - target)) <= 0.3f);
    assert(overshoot <= 1.0f);
    assert(settled_at <= (fabsf(target) > 100.0f ? 2500U : 1800U));
}

static void test_rate_pid(float target)
{
    nav_yaw_rate_control_t control;
    float commands[RUN_MS / STEP_MS];
    float measured = 0.0f;
    float peak = 0.0f;
    memset(commands, 0, sizeof(commands));
    nav_yaw_rate_control_reset(&control);
    for (uint32_t tick = 0U; tick < RUN_MS; tick += STEP_MS) {
        uint32_t index = tick / STEP_MS;
        uint32_t delayed = index > 7U ? index - 7U : 0U;
        measured += 0.40f * (PLANT_GAIN * commands[delayed] - measured);
        float command = nav_yaw_rate_control_step(
            &control, target, measured, STEP_MS * 0.001f, 1U
        );
        commands[index] = command;
        peak = fmaxf(peak, fabsf(measured));
    }
    printf("rate target %.1f: measured=%.3f peak_abs=%.3f\n",
           target, measured, peak);
    assert(fabsf(measured - target) <= 0.3f);
    assert(peak <= fabsf(target) * 1.35f);

    float feedforward = nav_yaw_rate_control_step(
        &control, target, 0.0f, STEP_MS * 0.001f, 0U
    );
    assert(fabsf(feedforward - target / PLANT_GAIN) <= 0.3f);
    assert(nav_yaw_rate_control_step(
        &control, 0.0f, measured, STEP_MS * 0.001f, 1U
    ) == 0.0f);
}

static void test_terminal_deadband(void)
{
    nav_yaw_control_t control;
    nav_yaw_control_reset(&control, 10.0f);
    assert(nav_yaw_control_step(
        &control, 10.0f - NAV_YAW_DEADBAND_DEG * 0.5f,
        0.0f, 1000U, 1000U, STEP_MS * 0.001f
    ) == 0.0f);
}

int main(void)
{
    test_angle_pid(90.0f);
    test_angle_pid(-90.0f);
    test_angle_pid(45.0f);
    test_angle_pid(-45.0f);
    test_angle_pid(-180.0f);
    test_rate_pid(45.0f);
    test_rate_pid(-90.0f);
    test_terminal_deadband();
    puts("PASS angle PD/PID and manual yaw-rate feedforward PID");
    return 0;
}
