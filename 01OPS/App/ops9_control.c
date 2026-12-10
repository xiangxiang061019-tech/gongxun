#include "ops9_control.h"
#include <math.h>
#include <string.h>

static control_para_t control_para;
#if !OPS9_ENCODER_ENABLED
static float last_yaw;
#endif

static float shortest_yaw_delta(float from_rad, float to_rad)
{
    float delta = to_rad - from_rad;
    if (delta < -OPS9_PI) delta += 2.0f * OPS9_PI;
    else if (delta > OPS9_PI) delta -= 2.0f * OPS9_PI;
    return delta;
}

#if OPS9_ENCODER_ENABLED
/* Each sample spans at least one tick. Reserve one FIFO slot. */
#define ODOM_WHEEL_QUEUE_LEN (OPS9_ODOM_MAX_YAW_GAP_MS + 2U)
/* Bounded replay spans multiple foreground passes at a slow IMU rate. */
#define ODOM_MAX_REPLAY_AGE_MS (OPS9_ODOM_MAX_YAW_GAP_MS + 20U)
typedef struct
{
    encoder_sample_t wheels;
    uint8_t direction;
} odom_step_t;

static odom_step_t pending_wheels[ODOM_WHEEL_QUEUE_LEN];
static uint16_t wheel_head, wheel_tail;
static uint8_t ops9_direction;
static imu_heading_sample_t yaw_left, yaw_right;
static uint8_t have_yaw_right;
static float yaw_rate_rad_per_ms;
static float yaw_left_continuous, yaw_right_continuous;
static uint8_t solver_direction;
static uint8_t solver_direction_valid;
static float solver_sine0, solver_cosine0, solver_sine1, solver_cosine1;
static float solver_inv_det;

/* Compare nearby uint32_t ticks without signed overflow or losing wrap. */
static uint8_t tick_before(uint32_t a, uint32_t b)
{
    return (uint8_t)((uint32_t)(a - b) >= 0x80000000U);
}

static void encoder_angles(uint8_t direction, float *alpha0, float *alpha1)
{
    /* Keep the four historical mounting-direction conventions, but express
     * each one as two measurement directions for the inverse solver. */
    *alpha0 = OPS9_ENCODER0_ALPHA_RAD;
    *alpha1 = OPS9_ENCODER1_ALPHA_RAD;
    switch (direction)
    {
        case 0U:
            *alpha0 += OPS9_PI;
            *alpha1 += OPS9_PI;
            break;
        case 1U:
            *alpha0 += OPS9_PI / 2.0f;
            *alpha1 += OPS9_PI / 2.0f;
            break;
        case 3U:
            *alpha0 += 3.0f * OPS9_PI / 2.0f;
            *alpha1 -= OPS9_PI / 2.0f;
            break;
        case 2U:
        default:
            break;
    }
}

static uint8_t solve_body_displacement(uint8_t direction, float d0, float d1,
    float delta_yaw, float *dx, float *dy)
{
    float corrected0, corrected1;
    if (solver_direction_valid == 0U || solver_direction != direction)
    {
        float alpha0, alpha1, determinant;
        encoder_angles(direction, &alpha0, &alpha1);
        solver_sine0 = sinf(alpha0);
        solver_cosine0 = cosf(alpha0);
        solver_sine1 = sinf(alpha1);
        solver_cosine1 = cosf(alpha1);
        determinant = solver_cosine0 * solver_sine1 - solver_sine0 * solver_cosine1;
        if (fabsf(determinant) < OPS9_POSE_DET_MIN) return 0U;
        solver_inv_det = 1.0f / determinant;
        solver_direction = direction;
        solver_direction_valid = 1U;
    }

    corrected0 = d0 - OPS9_ENCODER0_ROT_COEFF_M * delta_yaw;
    corrected1 = d1 - OPS9_ENCODER1_ROT_COEFF_M * delta_yaw;
    *dx = (corrected0 * solver_sine1 - solver_sine0 * corrected1) * solver_inv_det;
    *dy = (solver_cosine0 * corrected1 - corrected0 * solver_cosine1) * solver_inv_det;
    return 1U;
}

static uint8_t append_wheels(uint8_t direction, const encoder_sample_t *sample)
{
    uint16_t next = (uint16_t)((wheel_head + 1U) % ODOM_WHEEL_QUEUE_LEN);
    if (next == wheel_tail ||
        (uint32_t)(sample->end_ms - sample->start_ms) > ODOM_MAX_REPLAY_AGE_MS)
        return 0U;
    pending_wheels[wheel_head].wheels = *sample;
    pending_wheels[wheel_head].direction = direction;
    wheel_head = next;
    return 1U;
}

static uint8_t integrate_wheels(uint32_t capture_ms)
{
    unsigned budget = OPS9_ODOM_STEPS_PER_TASK;
    const float scale = 2.0f * OPS9_PI * OPS9_WHEEL_RADIUS_M / OPS9_ENCODER_PULSES;
    while (wheel_tail != wheel_head && budget > 0U)
    {
        const odom_step_t *step = &pending_wheels[wheel_tail];
        const encoder_sample_t *sample = &step->wheels;
        const uint8_t direction = step->direction;
        const uint32_t start_ms = control_para.pose_tick_ms;
        uint32_t end_ms, segment_ms, interval_ms;
        float fraction, delta_yaw, heading, dx, dy;

        if (!tick_before(start_ms, sample->end_ms) || tick_before(start_ms, sample->start_ms) ||
            (uint32_t)(capture_ms - start_ms) > ODOM_MAX_REPLAY_AGE_MS)
            return 0U;
        if (have_yaw_right == 0U)
        {
            imu_heading_result_t result = IMU_heading_take(&yaw_right);
            if (result == IMU_HEADING_EMPTY) break; /* Never extrapolate. */
            if (result == IMU_HEADING_LOST) return 0U;
            --budget;
            if (yaw_right.tick_ms == yaw_left.tick_ms)
            {
                yaw_left_continuous += shortest_yaw_delta(yaw_left.yaw_rad, yaw_right.yaw_rad);
                yaw_left = yaw_right;
                continue;
            }
            interval_ms = (uint32_t)(yaw_right.tick_ms - yaw_left.tick_ms);
            if (interval_ms > OPS9_ODOM_MAX_YAW_GAP_MS) return 0U;
            delta_yaw = shortest_yaw_delta(yaw_left.yaw_rad, yaw_right.yaw_rad);
            yaw_rate_rad_per_ms = delta_yaw / (float)interval_ms;
            yaw_right_continuous = yaw_left_continuous + delta_yaw;
            have_yaw_right = 1U;
            /* Loading a bracket and applying a segment are both bounded work. */
            if (budget == 0U) break;
        }
        if (tick_before(start_ms, yaw_left.tick_ms)) return 0U;
        if (!tick_before(start_ms, yaw_right.tick_ms))
        {
            /* The START baseline may be later than the first buffered IMU sample. */
            yaw_left = yaw_right;
            yaw_left_continuous = yaw_right_continuous;
            have_yaw_right = 0U;
            --budget;
            continue;
        }

        end_ms = tick_before(yaw_right.tick_ms, sample->end_ms) ? yaw_right.tick_ms : sample->end_ms;
        segment_ms = (uint32_t)(end_ms - start_ms);
        /* If an overrun interval crosses a bracket boundary, apportion its
         * pulses by duration; their exact subinterval times are unknown. */
        fraction = (start_ms == sample->start_ms && end_ms == sample->end_ms) ? 1.0f :
            (float)segment_ms / (float)(uint32_t)(sample->end_ms - sample->start_ms);
        delta_yaw = yaw_rate_rad_per_ms * (float)segment_ms;
        heading = yaw_left.yaw_rad + yaw_rate_rad_per_ms *
            ((float)(uint32_t)(start_ms - yaw_left.tick_ms) + 0.5f * (float)segment_ms);
        if (solve_body_displacement(direction, (float)sample->count[0] * scale * fraction,
            (float)sample->count[1] * scale * fraction, delta_yaw, &dx, &dy) == 0U)
            return 0U;

        control_para.chassis_line.x += dx;
        control_para.chassis_line.y += dy;
        if (dx != 0.0f || dy != 0.0f)
        {
            const float s = sinf(heading);
            const float c = cosf(heading);
            /* Apply the measured axis polarity after rotating into world coordinates. */
            control_para.chassis_pos.x -= dx * c - dy * s;
            control_para.chassis_pos.y += dx * s + dy * c;
        }
        control_para.chassis_pos.z = end_ms == yaw_right.tick_ms ? yaw_right_continuous :
            yaw_left_continuous + yaw_rate_rad_per_ms * (float)(uint32_t)(end_ms - yaw_left.tick_ms);
        control_para.pose_tick_ms = end_ms;
        if (end_ms == sample->end_ms)
            wheel_tail = (uint16_t)((wheel_tail + 1U) % ODOM_WHEEL_QUEUE_LEN);
        if (end_ms == yaw_right.tick_ms)
        {
            yaw_left = yaw_right;
            yaw_left_continuous = yaw_right_continuous;
            have_yaw_right = 0U;
        }
        --budget;
    }
    return 1U;
}
#endif

void Control_init(void)
{
    uint8_t i;
    memset(&control_para, 0, sizeof(control_para));
#if OPS9_ENCODER_ENABLED
    IMU_heading_end();
    wheel_head = wheel_tail = 0U;
    have_yaw_right = 0U;
    solver_direction_valid = 0U;
    ops9_direction = OPS9_DEFAULT_DIRECTION;
#else
    last_yaw = 0.0f;
#endif
    for (i = 0U; i < 2U; ++i)
        control_para.control_encoder_point[i] = get_encoder_para_point(i);
    control_para.control_imu_point = get_imu_para_point();
}

uint8_t Control_start(const IMU_para_t *imu)
{
    uint32_t irq_state;
#if OPS9_ENCODER_ENABLED
    imu_heading_sample_t anchor;
    if (imu->frame_valid == 0U || imu->heading_gap_ms > OPS9_ODOM_MAX_YAW_GAP_MS ||
        (uint32_t)(HAL_GetTick() - imu->last_update_tick) > OPS9_ODOM_MAX_YAW_GAP_MS)
        return 0U;
#else
    if (imu->frame_valid == 0U ||
        (uint32_t)(HAL_GetTick() - imu->last_update_tick) > OPS9_IMU_TIMEOUT_MS)
        return 0U;
#endif
    Control_init();
    /* Keep the first heading and encoder baseline ordered with respect to
     * USART/DMA callbacks, even if the first new frame arrives during START. */
    irq_state = __get_PRIMASK();
    __disable_irq();
#if OPS9_ENCODER_ENABLED
    if (IMU_heading_begin(&anchor) == 0U)
    {
        __set_PRIMASK(irq_state);
        return 0U;
    }
    yaw_left = anchor;
    yaw_left_continuous = anchor.yaw_rad;
    control_para.chassis_pos.z = anchor.yaw_rad;
#else
    IMU_para_t latest;
    IMU_get_snapshot(&latest);
    if (latest.frame_valid == 0U ||
        (uint32_t)(HAL_GetTick() - latest.last_update_tick) > OPS9_IMU_TIMEOUT_MS)
    {
        __set_PRIMASK(irq_state);
        return 0U;
    }
    last_yaw = latest.yaw;
    control_para.chassis_pos.z = last_yaw;
#endif
    /* START resets position, not the IMU angle reference. */
    control_para.pose_tick_ms = Encoder_init();
    control_para.pose_valid = 1U;
    __set_PRIMASK(irq_state);
    return 1U;
}

void Control_stop(void)
{
#if OPS9_ENCODER_ENABLED
    IMU_heading_end();
    wheel_head = wheel_tail = 0U;
    have_yaw_right = 0U;
#endif
    control_para.pose_valid = 0U;
    Encoder_stop();
}

void Control_task(uint8_t direction)
{
#if OPS9_ENCODER_ENABLED
    encoder_sample_t sample;
    uint8_t captured, i;
#else
    IMU_para_t imu;
    (void)direction;
#endif
    if (control_para.pose_valid == 0U) return;
    control_para.chassis_line.x = 0.0f;
    control_para.chassis_line.y = 0.0f;
#if OPS9_ENCODER_ENABLED
    if (direction < 4U) ops9_direction = direction;
    captured = Encoder_task(&sample);
    if (IMU_heading_healthy() != 0U &&
        (captured == 0U || append_wheels(ops9_direction, &sample) != 0U) &&
        integrate_wheels(sample.end_ms) != 0U && IMU_heading_healthy() != 0U &&
        (uint32_t)(sample.end_ms - control_para.pose_tick_ms) <= ODOM_MAX_REPLAY_AGE_MS)
    {
        for (i = 0U; i < 2U; ++i)
        {
            const encoder_para_t *encoder = control_para.control_encoder_point[i];
            control_para.wheel_para[i].angle = (float)encoder->total_count *
                (2.0f * OPS9_PI / OPS9_ENCODER_PULSES);
            control_para.wheel_para[i].len = control_para.wheel_para[i].angle * OPS9_WHEEL_RADIUS_M;
            control_para.wheel_para[i].rate = encoder->rate;
            control_para.wheel_para[i].speed = encoder->rate * OPS9_WHEEL_RADIUS_M;
        }
        return;
    }
#else
    IMU_get_snapshot(&imu);
    if (imu.frame_valid != 0U &&
        (uint32_t)(HAL_GetTick() - imu.last_update_tick) <= OPS9_IMU_TIMEOUT_MS)
    {
        control_para.chassis_pos.z += shortest_yaw_delta(last_yaw, imu.yaw);
        last_yaw = imu.yaw;
        control_para.pose_tick_ms = imu.last_update_tick;
        return;
    }
#endif
    control_para.pose_valid = 0U;
    ++control_para.imu_invalid_samples;
}

const control_para_t *get_control_para_point(void)
{
    return &control_para;
}

/* Startup/session orchestration lives in this existing build unit. */
#include "ops9_session.h"
#include "robot_com.h"
#include "encoder.h"
#include "imu.h"

static ops9_session_state_t session_state;
static uint8_t session_direction;
#if OPS9_ENCODER_ENABLED
static uint32_t last_reported_pose_ms;
#endif
static imu_hw_cal_status_t reported_hw_cal_status;

static uint8_t hw_cal_active(imu_hw_cal_status_t status)
{
    return (uint8_t)(status == IMU_HW_CAL_STARTING ||
        status == IMU_HW_CAL_RUNNING || status == IMU_HW_CAL_STOPPING ||
        status == IMU_HW_CAL_TX_ERROR);
}

static void report_boot_zero_error(void)
{
    Robot_com_reply(IMU_boot_zero_error() == IMU_BOOT_ZERO_TX_ERROR ?
        "ERR,IMU_ZERO_TX\r\n" : "ERR,IMU_ZERO_TIMEOUT\r\n");
}

static const char *session_name(void)
{
    switch (session_state)
    {
        case OPS9_WAIT_START: return "WAIT";
        case OPS9_CALIBRATING: return "CALIBRATING";
        case OPS9_RUNNING: return "RUNNING";
        default: return "ERROR";
    }
}

void Ops9_session_init(void)
{
    session_state = OPS9_WAIT_START;
    session_direction = OPS9_DEFAULT_DIRECTION;
    reported_hw_cal_status = IMU_HW_CAL_IDLE;
    Robot_com_set_streaming(0U);
    Control_init();
    Control_stop();
}

ops9_session_state_t Ops9_session_state(void) { return session_state; }

void Ops9_session_task(void)
{
    uint8_t command;
    uint8_t status_requested = 0U;
    uint8_t just_started = 0U;
    IMU_para_t imu;
    while (Robot_com_take_command(&command) != 0U)
    {
        if (command == ROBOT_CMD_START)
        {
            IMU_get_snapshot(&imu);
            if (hw_cal_active(imu.hw_cal_status) != 0U)
                Robot_com_reply("ERR,IMUCAL_ACTIVE\r\n");
            else if (IMU_boot_zero_error() != IMU_BOOT_ZERO_NO_ERROR)
                report_boot_zero_error();
            else if (session_state == OPS9_RUNNING) Robot_com_reply("OK,RUNNING\r\n");
            else if (session_state == OPS9_CALIBRATING) Robot_com_reply("OK,CALIBRATING\r\n");
            else
            {
                Robot_com_set_streaming(0U);
                Control_stop();
                /* HWT101 handles power-on calibration internally. START only
                 * establishes the OPS9 pose origin and begins reporting. */
                session_state = OPS9_CALIBRATING;
                Robot_com_reply("OK,CALIBRATING\r\n");
            }
        }
        else if (command == ROBOT_CMD_STOP)
        {
            Robot_com_set_streaming(0U);
            Control_stop();
            session_state = OPS9_WAIT_START;
            Robot_com_reply("OK,STOP\r\n");
        }
        else if (command == ROBOT_CMD_STATUS) status_requested = 1U;
        else if (command == ROBOT_CMD_IMU_CAL)
        {
            Robot_com_set_streaming(0U);
            Control_stop();
            session_state = OPS9_WAIT_START;
            if (IMU_boot_zero_error() != IMU_BOOT_ZERO_NO_ERROR)
                report_boot_zero_error();
            else if (IMU_boot_zero_pending() != 0U)
                Robot_com_reply("ERR,IMU_ZERO_PENDING\r\n");
            else if (IMU_hw_bias_calibration_start() != 0U)
            {
                reported_hw_cal_status = IMU_HW_CAL_STARTING;
                Robot_com_reply("OK,IMUCAL_START,KEEP_STILL_MS=20000\r\n");
            }
            else Robot_com_reply("ERR,IMUCAL_BUSY\r\n");
        }
        else if (command == ROBOT_CMD_IMU_CAL_CANCEL)
        {
            IMU_get_snapshot(&imu);
            if (hw_cal_active(imu.hw_cal_status) != 0U)
            {
                IMU_hw_bias_calibration_cancel();
                Robot_com_reply("OK,IMUCAL_STOPPING\r\n");
            }
            else Robot_com_reply("ERR,IMUCAL_IDLE\r\n");
        }
        else if (command == 0x22U)
        {
            Robot_com_set_streaming(0U);
            NVIC_SystemReset();
            return;
        }
        else if (command >= 0x30U && command <= 0x33U)
            session_direction = (uint8_t)(command - 0x30U);
    }
    IMU_get_snapshot(&imu);
    if (imu.hw_cal_status != reported_hw_cal_status)
    {
        reported_hw_cal_status = imu.hw_cal_status;
        if (imu.hw_cal_status == IMU_HW_CAL_DONE)
            Robot_com_reply("OK,IMUCAL_DONE\r\n");
        else if (imu.hw_cal_status == IMU_HW_CAL_CANCELLED)
            Robot_com_reply("OK,IMUCAL_CANCELLED\r\n");
        else if (imu.hw_cal_status == IMU_HW_CAL_TX_ERROR)
            Robot_com_reply("ERR,IMUCAL_TX\r\n");
    }
    if (session_state == OPS9_CALIBRATING)
    {
        IMU_get_snapshot(&imu);
        if (IMU_boot_zero_error() != IMU_BOOT_ZERO_NO_ERROR)
        {
            session_state = OPS9_WAIT_START;
            report_boot_zero_error();
        }
        else if (IMU_boot_zero_done() != 0U && Control_start(&imu) != 0U)
        {
            session_state = OPS9_RUNNING;
#if OPS9_ENCODER_ENABLED
            last_reported_pose_ms = control_para.pose_tick_ms;
#endif
            Robot_com_reply("OK,READY\r\n");
            Robot_com_set_streaming(1U);
            just_started = 1U;
        }
    }
    if (session_state == OPS9_RUNNING && just_started == 0U)
    {
        Control_task(session_direction);
        if (control_para.pose_valid == 0U)
        {
            /* Do not stream an apparently healthy pose after losing the
             * time-aligned wheel/heading history. A new START is required. */
            Control_stop();
            Robot_com_set_streaming(0U);
            session_state = OPS9_POSE_ERROR;
        }
    }
    /* Report the state after odometry has checked this tick's history. */
    if (status_requested != 0U) Robot_com_report_status(session_name());
    if (session_state == OPS9_RUNNING && just_started == 0U)
    {
#if OPS9_ENCODER_ENABLED
        /* Do not give the last confirmed pose a new sequence while waiting
         * for another bracket. A consumer treats each sequence as new data. */
        if (control_para.pose_tick_ms != last_reported_pose_ms && Robot_com_send_data() != 0U)
            last_reported_pose_ms = control_para.pose_tick_ms;
#else
        (void)Robot_com_send_data();
#endif
        if ((HAL_GetTick() % 100U) < OPS9_TASK_PERIOD_MS) Robot_com_send_imu_diagnostic();
    }
}
