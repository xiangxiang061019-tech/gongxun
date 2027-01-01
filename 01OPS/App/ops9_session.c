#include "ops9_session.h"
#include "app_config.h"
#include "calibration.h"
#include "ops9_control.h"
#include "ops_link.h"
#include <string.h>

static uint32_t last_pose_ms;
static const IMU_para_t *imu;
static uint8_t quiet;

static uint16_t flags(void)
{
    return (uint16_t)(Control_flags() |
        (imu->zupt ? ZUPT_LOCKED : 0U) | (imu->gyro_valid ? GYRO_VALID : 0U) |
        (imu->frame_valid ? IMU_VALID : 0U) | (imu->busy ? IMUCAL_BUSY : 0U) |
        (quiet ? ENCODER_QUIET : 0U));
}

static uint8_t execute(uint32_t now, const ops_cmd_t *cmd)
{
    ops9_cal_t cal;
    ops_position_t p;
    if (cmd->cmd < ZERO_ORIGIN || cmd->cmd > GET_CAL || cmd->reserved ||
        cmd->subflags > (cmd->cmd == SET_CAL_SAVE ? 1U : 0U)) return BAD_PARAM;
    if (cmd->cmd == SET_CAL_SAVE)
    {
        memcpy(&cal, cmd->arg, sizeof(cal));
        if (!Cal_valid(&cal)) return BAD_PARAM;
    }
    else
    {
        uint32_t words[6];
        memcpy(words, cmd->arg, sizeof(words));
        if ((words[3] | words[4] | words[5]) ||
            (cmd->cmd != SET_POSE && (words[0] | words[1] | words[2]))) return BAD_PARAM;
    }
    if (cmd->cmd == GET_CAL) return OPS_OK;
    if (imu->busy) return BUSY;
    if (!imu->frame_valid || imu->age_ms > OPS9_ODOM_MAX_YAW_GAP_MS) return NOT_READY;
    if (cmd->cmd == ZERO_ORIGIN)
    {
        Control_zero_pose(0, 0, 0);
        return OPS_OK;
    }
    if (cmd->cmd == SET_POSE)
    {
        memcpy(&p, cmd->arg, sizeof(p));
        Control_zero_pose(p.x_cmm, p.y_cmm, p.yaw_mdeg);
        return OPS_OK;
    }
    /* An uncalibrated DC offset can prevent the normal ZUPT lock. */
    if (cmd->subflags || cmd->cmd == IMU_BIAS_CAL)
    {
        if (!quiet || !Encoder_idle()) return MOVING;
        if (!imu->gyro_valid) return NOT_READY;
        if (!imu->still_pp) return MOVING;
    }
    if (!(Control_flags() & POSE_VALID)) return NOT_READY;
    if (cmd->cmd == IMU_BIAS_CAL)
    {
        Control_hold();
        IMU_cal_begin(now);
        return OPS_OK;
    }
    if (cmd->subflags && !Cal_store(&cal)) return FLASH_FAIL;
    Control_set_cal(&cal, cmd->subflags);
    return OPS_OK;
}

static void reply(uint32_t now, const ops_request_t *request)
{
    ops_ack_t ack;
    ack.req_seq = request->seq;
    ack.cmd = request->data.cmd;
    ack.status = execute(now, &request->data);
    ack.epoch_id = Control_epoch();
    ack.flags = flags();
    ack.cal = *Control_get_cal();
    Link_queue(OPS_ACK, &ack);
}

static int16_t scaled16(float x)
{
    if (x > 32767.0f) return 32767;
    if (x < -32767.0f) return -32767;
    return (int16_t)(x + (x < 0.0f ? -0.5f : 0.5f));
}

static void publish(uint32_t now)
{
    ops_pose_t p;
    p.tick_ms = now;
    p.epoch_id = Control_epoch();
    p.flags = flags();
    Control_position(&p.position);
    p.gz_cdps = imu->gyro_valid ?
        scaled16((imu->gyro_z_dps - imu->gyro_z_bias_dps) * 100.0f) : 0;
    p.b53_mdps = scaled16(imu->b_53 * (1000.0f * OPS9_DEG_PER_RAD));
    p.b52_mdps = scaled16(imu->gyro_z_bias_dps * 1000.0f);
    p.imu_age_ms = imu->age_ms;
    Link_queue(OPS_POSE, &p);
}

void Ops9_init(void)
{
    Encoder_init();
    IMU_init();
    Control_init(OPS9_DEFAULT_DIRECTION);
    Link_init();
    last_pose_ms = 0U;
}

void Ops9_tick(uint32_t now)
{
    wheel_sample_t wheels;
    uint16_t previous = Control_epoch();
    const ops_request_t *r;
    Encoder_sample(&wheels);
    quiet = wheels.quiet;
    imu = IMU_tick(now, quiet);
    Control_tick(now, &wheels, imu);
    Link_poll(now);
    /* Reserve one slot for POSE. Epoch-changing requests are separated
     * by their first pose, and ACK is always enqueued first. */
    while (Link_free() >= 2U && (r = Link_next()) != NULL)
    {
        reply(now, r);
        if (Control_epoch() != previous) break;
    }
    if (Control_epoch() && Link_free())
    {
        uint32_t elapsed = now - last_pose_ms;
        if (Control_epoch() != previous || elapsed >= OPS9_TX_PERIOD_MS)
        {
            publish(now);
            last_pose_ms = Control_epoch() != previous ? now :
                now - elapsed % OPS9_TX_PERIOD_MS;
        }
    }
}
