#include "nav/nav_track.h"
#include "config/config_app.h"
#include "nav/nav_yaw_control.h"
#include "rk/rk_protocol.h"
#include <math.h>
#include <string.h>

#define PI180 0.01745329252f
#define FIELD_SIZE 2400U
#define STOP_BIT 0x8000U
#define DWELL_BIT 0x4000U
#define SPEED_MASK 0x3FFFU
#define MAX_CROSS_MM 300.0f
#define CROSS_SOFT_MM 25.0f
#define CROSS_MIN_SCALE 0.60f
#define CROSS_FAULT_GRACE_MS 1200U
#define MAX_TURN_DRIFT_MM 15.0f
#define STOP_POS_MM 3.0f
#define DOCK_POS_MM 1.0f
#define STOP_YAW_DEG 0.3f
#define DOCK_YAW_DEG 0.3f
#define SETTLE_MS 200U
#define DEST_DWELL_MS 2000U
#define PIVOT_FINAL_DEG 35.0f
#define POINT_TIMEOUT_MS 12000U
#define POINT_ADVANCE_MM 20.0f
#define POINT_ADVANCE_CROSS_MM 300.0f
#define CROSS_GAIN 0.45f
#define LATERAL_LIMIT_MM_S 30.0f
#define HEADING_GUARD_DEG 45.0f
#define TIMED_POS_KP 0.35f
#define TIMED_CROSS_KP 1.20f
#define TIMED_LATERAL_LIMIT_MM_S 90.0f
#define TIMED_END_POS_KP 1.00f
#define TIMED_END_POS_KI 0.20f
#define TIMED_END_POS_I_LIMIT 100.0f
#define TIMED_YAW_KP 0.70f
#define TIMED_YAW_KD 0.20f
#define TIMED_END_YAW_KP 2.00f
#define TIMED_END_YAW_KI 0.08f
#define TIMED_END_YAW_I_LIMIT 10.0f
#define TIMED_END_YAW_KD 0.80f
#define YAW_DEADBAND_DEG 0.15f
#define YAW_STOP_RATE_DPS 1.0f
#define STOP_CONFIRM_FRAMES 3U
#define TIMED_PIVOT_DEG_S 100.0f
#define CMD_ACCEL_MM_S2 900.0f
#define ROUTE_ACCEL_MM_S2 900.0f
#define ROUTE_DECEL_MM_S2 400.0f

typedef struct { float x, y, yaw, speed; uint8_t stop, dwell; } sample_t;

static struct {
    uint8_t wire[NAV_MAX_POINTS * NAV_SAMPLE_BYTES];
    ops_pose_t raw;
    nav_snapshot_t status;
    uint16_t received, crc, rx_crc;
    uint32_t generation, target_ms, settle_ms, cross_ms;
    uint32_t leg_start_ms, leg_duration_ms;
    uint16_t leg_start_index, leg_end_index;
    uint8_t aligned, settling, samples_valid;
    uint8_t cross_fault, leg_end;
    float cos_map, sin_map, dx, dy, yaw_offset, forward_speed;
    float cmd_vx, cmd_vy, cmd_yaw;
    float end_i_x, end_i_y, end_i_yaw;
    uint8_t stop_confirm;
    float last_yaw_meas, yaw_rate_dps;
    uint32_t yaw_rate_ms;
    uint8_t yaw_rate_valid;
    nav_yaw_control_t yaw_control;
    uint16_t yaw_control_index;
    uint8_t yaw_control_active;
} track;

static float limit(float x, float max) { return fmaxf(-max, fminf(max, x)); }

static float wrap(float yaw)
{
    float a = fmodf(yaw + 180.0f, 360.0f);
    return (a < 0.0f ? a + 360.0f : a) - 180.0f;
}

static sample_t sample(uint16_t index)
{
    const uint8_t *p = track.wire + index * NAV_SAMPLE_BYTES;
    uint16_t s = rk_protocol_read_u16(p + 6);
    return (sample_t){rk_protocol_read_u16(p), rk_protocol_read_u16(p + 2),
        rk_protocol_read_i16(p + 4) * 0.01f, s & SPEED_MASK,
        (s & STOP_BIT) != 0U, (s & DWELL_BIT) != 0U};
}

static uint8_t raw_fresh(uint32_t now)
{
    return track.raw.valid && track.raw.ready && isfinite(track.raw.x_mm) &&
           isfinite(track.raw.y_mm) && isfinite(track.raw.yaw_deg) &&
           (int32_t)(now - track.raw.last_pose_ms) <= (int32_t)NAV_POSE_FRESH_MS;
}

static void finish(uint8_t state, uint8_t error)
{
    track.status.state = state;
    track.status.error = error;
    track.status.at_stop = 0U;
    track.settling = 0U;
    track.forward_speed = 0.0f;
    track.cross_fault = 0U;
    track.leg_end = 0U;
    track.cmd_vx = track.cmd_vy = track.cmd_yaw = 0.0f;
    track.end_i_x = track.end_i_y = track.end_i_yaw = 0.0f;
    track.stop_confirm = 0U;
    track.yaw_rate_valid = 0U;
    track.yaw_control_active = 0U;
}

void nav_track_init(void) { memset(&track, 0, sizeof(track)); }

void nav_track_observe(const ops_pose_t *raw, uint32_t now)
{
    track.raw = *raw;
#if OPS_COORD_USE_DISPLAY
    /* Legacy PC display swap: (OPS Y, OPS X) -> field (X,Y). */
    track.raw.x_mm = raw->y_mm;
    track.raw.y_mm = raw->x_mm;
#else
    /* New 01OPS firmware already outputs field X/Y. */
    track.raw.x_mm = raw->x_mm;
    track.raw.y_mm = raw->y_mm;
#endif
    if (track.aligned && raw->generation != track.generation) track.aligned = 0U;
    track.status.calibrated = track.aligned;
    track.status.pose_valid = track.aligned && raw_fresh(now);
    if (track.status.pose_valid) {
        track.status.x = track.cos_map * track.raw.x_mm - track.sin_map * track.raw.y_mm + track.dx;
        track.status.y = track.sin_map * track.raw.x_mm + track.cos_map * track.raw.y_mm + track.dy;
        /* OPS A 与车体/场地逆时针航向同向。 */
        track.status.yaw = wrap(raw->yaw_deg + track.yaw_offset);
        if (raw->yaw_rate_valid && isfinite(raw->yaw_rate_dps)) {
            track.yaw_rate_dps = 0.80f * track.yaw_rate_dps +
                                 0.20f * raw->yaw_rate_dps;
            track.yaw_rate_ms = raw->yaw_rate_ms;
            track.yaw_rate_valid = 1U;
        } else if (track.yaw_rate_valid && raw->last_pose_ms != track.yaw_rate_ms) {
            uint32_t dt = raw->last_pose_ms - track.yaw_rate_ms;
            if (dt > 0U && dt <= 200U) {
                float rate = wrap(track.status.yaw - track.last_yaw_meas) *
                             1000.0f / (float)dt;
                track.yaw_rate_dps = 0.65f * track.yaw_rate_dps + 0.35f * rate;
            }
        }
        track.last_yaw_meas = track.status.yaw;
        track.yaw_rate_ms = raw->last_pose_ms;
        track.yaw_rate_valid = 1U;
    } else {
        track.yaw_rate_valid = 0U;
    }
}

static uint8_t align(const uint8_t *p, uint32_t now, uint8_t stationary)
{
    if (!stationary || nav_track_running()) return NAV_BUSY;
    if (!raw_fresh(now)) return NAV_WAIT_POSE;
    uint16_t x = rk_protocol_read_u16(p), y = rk_protocol_read_u16(p + 2);
    int32_t yaw = rk_protocol_read_i32(p + 4);
    if (x > FIELD_SIZE || y > FIELD_SIZE || yaw < -180000 || yaw > 180000) return NAV_BAD_PACKET;
    track.yaw_offset = wrap(yaw * 0.001f - track.raw.yaw_deg);
    /* 场地起点固定为 0°，位置轴已经由 -OPS_Y/+OPS_X 换到场地轴；
     * 不再把 OPS 的零偏角叠加到位置旋转上。 */
    float angle = yaw * 0.001f * PI180;
    track.cos_map = cosf(angle);
    track.sin_map = sinf(angle);
    track.dx = x - (track.cos_map * track.raw.x_mm - track.sin_map * track.raw.y_mm);
    track.dy = y - (track.sin_map * track.raw.x_mm + track.cos_map * track.raw.y_mm);
    track.generation = track.raw.generation;
    track.aligned = track.status.calibrated = track.status.pose_valid = 1U;
    track.cmd_vx = track.cmd_vy = track.cmd_yaw = 0.0f;
    track.end_i_x = track.end_i_y = track.end_i_yaw = 0.0f;
    track.stop_confirm = 0U;
    track.yaw_rate_valid = 0U;
    track.status.x = x;
    track.status.y = y;
    track.status.yaw = wrap(yaw * 0.001f);
    track.status.id = track.status.count = track.status.index = 0U;
    track.received = 0U;
    finish(NAV_IDLE, NAV_OK);
    return NAV_OK;
}

static uint8_t validate_samples(uint16_t index, uint16_t count)
{
    sample_t a = sample(index ? index - 1U : 0U);
    for (uint16_t i = index; i < index + count; ++i) {
        sample_t b = sample(i);
        if (b.x < 150.0f || b.x > FIELD_SIZE - 150U ||
            b.y < 150.0f || b.y > FIELD_SIZE - 150U ||
            fabsf(b.yaw) > 180.0f || b.speed > NAV_MAX_SPEED_MM_S) return 0U;
        if (i == 0U) {
            if (!b.stop || b.speed != 0.0f) return 0U;
        } else {
            float dist = hypotf(b.x - a.x, b.y - a.y);
            float d = fabsf(wrap(b.yaw - a.yaw));
            if (dist < 0.5f) {
                if (b.speed != 0.0f || d < 0.01f || d > 180.1f) return 0U;
            } else if (dist > 65.0f || b.speed < 5.0f || d > 30.0f) return 0U;
        }
        a = b;
    }
    return (index + count < track.status.count) || a.stop;
}

typedef struct {
    float x, y, yaw, vx, vy, w;
    uint16_t index;
    uint8_t at_end;
} timed_target_t;

static uint32_t segment_duration_ms(sample_t a, sample_t b)
{
    float dist = hypotf(b.x - a.x, b.y - a.y);
    float dyaw = fabsf(wrap(b.yaw - a.yaw));
    float speed = fmaxf(5.0f, 0.5f * (a.speed + b.speed));
    if (a.speed < 5.0f) speed = fmaxf(5.0f, b.speed);
    float linear = dist / speed * 1000.0f;
    float turn = dyaw / TIMED_PIVOT_DEG_S * 1000.0f;
    float duration = dist < 0.5f ? turn : fmaxf(linear, turn);
    return (uint32_t)fmaxf(20.0f, duration);
}

static uint16_t next_stop_index(uint16_t start)
{
    for (uint16_t i = start + 1U; i < track.status.count; ++i) {
        if (sample(i).stop) return i;
    }
    return track.status.count - 1U;
}

static uint8_t pivot_end_segment(void)
{
    if (track.leg_end_index <= track.leg_start_index) return 0U;
    sample_t a = sample(track.leg_end_index - 1U);
    sample_t b = sample(track.leg_end_index);
    return (uint8_t)(hypotf(b.x - a.x, b.y - a.y) < 0.5f);
}

static uint8_t pivot_leg(void)
{
    if (track.leg_end_index < track.leg_start_index) return 0U;
    sample_t a = sample(track.leg_start_index);
    sample_t b = sample(track.leg_end_index);
    return (uint8_t)(hypotf(b.x - a.x, b.y - a.y) < 0.5f &&
                     fabsf(wrap(b.yaw - a.yaw)) > 0.01f);
}

static void start_leg(uint32_t now, uint16_t start)
{
    track.leg_start_index = start;
    track.leg_end_index = next_stop_index(start);
    track.leg_duration_ms = 0U;
    for (uint16_t i = start; i < track.leg_end_index; ++i) {
        track.leg_duration_ms += segment_duration_ms(sample(i), sample(i + 1U));
    }
    if (track.leg_duration_ms < 20U) track.leg_duration_ms = 20U;
    track.leg_start_ms = now;
    track.leg_end = 0U;
    track.settling = 0U;
    track.status.at_stop = 0U;
    track.status.index = start < track.status.count ? (uint16_t)(start + 1U) : start;
    track.forward_speed = 0.0f;
    track.cmd_vx = track.cmd_vy = track.cmd_yaw = 0.0f;
    track.end_i_x = track.end_i_y = track.end_i_yaw = 0.0f;
    track.stop_confirm = 0U;
}

static uint8_t complete_stopped_leg(uint32_t now, uint8_t stopped)
{
    track.status.at_stop = 1U;
    if (!stopped) {
        track.settling = 0U;
        return 0U;
    }
    if (!track.settling) {
        track.settling = 1U;
        track.settle_ms = now;
    }
    uint32_t dwell_ms = sample(track.leg_end_index).dwell ? DEST_DWELL_MS : 0U;
    if (dwell_ms != 0U && (uint32_t)(now - track.settle_ms) < dwell_ms) return 0U;
    track.status.at_stop = track.settling = 0U;
    if (track.leg_end_index + 1U >= track.status.count) {
        track.status.index = track.status.count;
        finish(NAV_DONE, NAV_OK);
    } else {
        start_leg(now, track.leg_end_index);
    }
    return 1U;
}

#if 1
static timed_target_t timed_target(uint32_t elapsed)
{
    timed_target_t t = {0};
    if (elapsed >= track.leg_duration_ms) {
        sample_t e = sample(track.leg_end_index);
        t.x = e.x; t.y = e.y; t.yaw = e.yaw;
        t.index = track.leg_end_index; t.at_end = 1U;
        return t;
    }
    uint32_t acc = 0U;
    for (uint16_t i = track.leg_start_index; i < track.leg_end_index; ++i) {
        sample_t a = sample(i), b = sample(i + 1U);
        uint32_t dt = segment_duration_ms(a, b);
        if (elapsed <= acc + dt) {
            float frac = (float)(elapsed - acc) / (float)dt;
            frac = fmaxf(0.0f, fminf(1.0f, frac));
            float dyaw = wrap(b.yaw - a.yaw);
            t.x = a.x + frac * (b.x - a.x);
            t.y = a.y + frac * (b.y - a.y);
            t.yaw = wrap(a.yaw + frac * dyaw);
            t.vx = (b.x - a.x) / (dt * 0.001f);
            t.vy = (b.y - a.y) / (dt * 0.001f);
            t.w = dyaw / (dt * 0.001f);
            t.index = (uint16_t)(i + 1U);
            return t;
        }
        acc += dt;
    }
    sample_t e = sample(track.leg_end_index);
    t.x = e.x; t.y = e.y; t.yaw = e.yaw;
    t.index = track.leg_end_index; t.at_end = 1U;
    return t;
}
#endif

uint8_t nav_track_start_local(uint32_t now, uint8_t stationary)
{
    if (nav_track_running()) return NAV_BUSY;
    if (!stationary || track.status.state != NAV_READY) return NAV_INHIBITED;
    if (!track.status.pose_valid || !raw_fresh(now)) return NAV_WAIT_POSE;
    sample_t start = sample(0);
    if (hypotf(start.x - track.status.x, start.y - track.status.y) > 12.0f ||
        fabsf(wrap(start.yaw - track.status.yaw)) > 5.0f) return NAV_NOT_AT_START;
    finish(NAV_RUNNING, NAV_OK);
    start_leg(now, 0U);
    return NAV_OK;
}

uint8_t nav_track_command(uint8_t op, const uint8_t *p, uint16_t len, uint32_t now, uint8_t stationary)
{
    if (op == NAV_CMD_STOP) {
        if (len != 0U) return NAV_BAD_PACKET;
        if (nav_track_running()) finish(NAV_STOPPED, NAV_OK);
        return NAV_OK;
    }
    if (op == NAV_CMD_ALIGN) return len == 8U ? align(p, now, stationary) : NAV_BAD_PACKET;
    if (op == NAV_CMD_BEGIN) {
        if (len != 7U || p[0] != NAV_UPLOAD_VERSION) return NAV_BAD_PACKET;
        if (nav_track_running()) return NAV_BUSY;
        uint16_t id = rk_protocol_read_u16(p + 1), count = rk_protocol_read_u16(p + 3);
        uint16_t crc = rk_protocol_read_u16(p + 5);
        if (!id || count < 2U || count > NAV_MAX_POINTS) return NAV_BAD_PACKET;
        if ((track.status.state == NAV_RECEIVING || track.status.state == NAV_READY) &&
            id == track.status.id && count == track.status.count && crc == track.crc) return NAV_OK;
        track.status.id = id;
        track.status.count = count;
        track.status.index = track.received = 0U;
        track.crc = crc;
        track.rx_crc = 0xFFFFU;
        track.samples_valid = 1U;
        finish(NAV_RECEIVING, NAV_OK);
        return NAV_OK;
    }
    if (len < 2U) return NAV_BAD_PACKET;
    if (!track.status.id || rk_protocol_read_u16(p) != track.status.id) return NAV_BAD_ID;
    switch (op) {
    case NAV_CMD_DATA: {
        if (len < 4U + NAV_SAMPLE_BYTES || len > 4U + NAV_CHUNK_MAX * NAV_SAMPLE_BYTES ||
            (len - 4U) % NAV_SAMPLE_BYTES) return NAV_BAD_PACKET;
        if (track.status.state != NAV_RECEIVING) return NAV_BUSY;
        uint16_t index = rk_protocol_read_u16(p + 2), count = (len - 4U) / NAV_SAMPLE_BYTES;
        if (index > track.received || (uint32_t)index + count > track.status.count) return NAV_BAD_ORDER;
        uint8_t *dest = track.wire + index * NAV_SAMPLE_BYTES;
        if (index < track.received) {
            if ((uint32_t)index + count > track.received || memcmp(dest, p + 4, len - 4U) != 0)
                return NAV_BAD_ORDER;
            return NAV_OK;
        }
        memcpy(dest, p + 4, len - 4U);
        track.rx_crc = rk_protocol_crc16_update(track.rx_crc, dest, len - 4U);
        if (track.samples_valid) track.samples_valid = validate_samples(index, count);
        track.received += count;
        track.status.index = track.received;
        return NAV_OK;
    }
    case NAV_CMD_COMMIT:
        if (len != 2U) return NAV_BAD_PACKET;
        if (track.status.state == NAV_READY) return NAV_OK;
        if (track.status.state != NAV_RECEIVING || track.received != track.status.count) return NAV_BAD_ORDER;
        if (track.rx_crc != track.crc) {
            finish(NAV_ERROR, NAV_BAD_CRC);
            return NAV_BAD_CRC;
        }
        if (!track.samples_valid) {
            finish(NAV_ERROR, NAV_BAD_PACKET);
            return NAV_BAD_PACKET;
        }
        track.status.index = 0U;
        finish(NAV_READY, NAV_OK);
        return NAV_OK;
    case NAV_CMD_START: {
        if (len != 2U) return NAV_BAD_PACKET;
        return nav_track_start_local(now, stationary);
    }
    default: return NAV_BAD_PACKET;
    }
}

static void output_world(float vx, float vy, float yaw, nav_output_t *out)
{
    float a = track.status.yaw * PI180, c = cosf(a), s = sinf(a);
    /* 场地 yaw：0° 朝 +Y，90° 朝 -X，逆时针为正。 */
    out->forward = -s * vx + c * vy;
    out->left = NAV_LATERAL_COMMAND_SIGN * limit(-c * vx - s * vy, 90.0f);
    out->yaw = NAV_YAW_COMMAND_SIGN * limit(yaw, NAV_MAX_YAW_DEG_S);
}

#if 0
static void next_point(uint32_t now)
{
    track.cross_fault = 0U;
    if (track.status.index + 1U >= track.status.count) {
        track.status.index = track.status.count;
        finish(NAV_DONE, NAV_OK);
    } else {
        ++track.status.index;
        track.target_ms = now;
    }
}

static float distance_to_stop(uint16_t index, float remaining, sample_t b)
{
    while (!b.stop && index + 1U < track.status.count && remaining < 180.0f) {
        sample_t next = sample(++index);
        remaining += hypotf(next.x - b.x, next.y - b.y);
        b = next;
    }
    return remaining;
}

#if 0
void nav_track_update(uint32_t now, uint8_t allowed, uint8_t stopped, nav_output_t *out)
{
    *out = (nav_output_t){0};
    if (!nav_track_running()) return;
    if (!track.status.pose_valid || !raw_fresh(now)) { finish(NAV_ERROR, NAV_WAIT_POSE); return; }
    if (!allowed) { finish(NAV_ERROR, NAV_INHIBITED); return; }
    if (now - track.target_ms > POINT_TIMEOUT_MS) { finish(NAV_ERROR, NAV_TIMED_OUT); return; }

    for (uint8_t advance = 0U; advance < 6U; ++advance) {
        uint16_t index = track.status.index;
        sample_t a = sample(index - 1U), b = sample(index);
        float ex = b.x - track.status.x, ey = b.y - track.status.y;
        float error = hypotf(ex, ey), yaw_error = wrap(b.yaw - track.status.yaw);
        /* A 300 mm chassis at the edge has almost no angular clearance. */
        float edge_dist = fminf(fminf(b.x, b.y), fminf(FIELD_SIZE - b.x, FIELD_SIZE - b.y));
        float yaw_tolerance = edge_dist < 155.0f ? DOCK_YAW_DEG : STOP_YAW_DEG;
        float dx = b.x - a.x, dy = b.y - a.y, length = hypotf(dx, dy);
        if (b.stop && error <= STOP_POS_MM && fabsf(yaw_error) <= yaw_tolerance) {
            track.forward_speed = 0.0f;
            track.status.at_stop = 1U;
            if (!stopped) { track.settling = 0U; return; }
            if (!track.settling) { track.settling = 1U; track.settle_ms = now; }
            if ((int32_t)(track.raw.last_pose_ms - track.settle_ms) >= (int32_t)SETTLE_MS) {
                track.status.at_stop = track.settling = 0U;
                next_point(now);
            }
            return;
        }
        track.status.at_stop = track.settling = 0U;
        if (length < 0.5f) {
            /* Reach the pivot point first, then rotate as one continuous turn. */
            if (error > STOP_POS_MM) {
                output_world(limit(1.2f * ex, 80.0f),
                             limit(1.2f * ey, 80.0f),
                             limit(2.0f * yaw_error, 20.0f), out);
                return;
            }
            if (error <= STOP_POS_MM && fabsf(yaw_error) <= yaw_tolerance) {
                next_point(now);
                continue;
            }
            output_world(0.0f, 0.0f, limit(2.8f * yaw_error, 60.0f), out);
            return;
        }

        float ux = dx / length, uy = dy / length;
        float remaining = ex * ux + ey * uy, cross = -ex * uy + ey * ux;
        /* A curved route can cut a few mm inside a corner.  Near a non-stop
         * point, transition to the next segment before applying the strict
         * cross-track guard, otherwise a normal corner cut aborts the route. */
        if (!b.stop && remaining <= POINT_ADVANCE_MM &&
            fabsf(cross) <= POINT_ADVANCE_CROSS_MM) {
            next_point(now);
            continue;
        }
        if (fabsf(cross) > MAX_CROSS_MM || remaining > length + MAX_CROSS_MM ||
            remaining < -MAX_CROSS_MM) {
            if (!track.cross_fault) {
                track.cross_fault = 1U;
                track.cross_ms = now;
            } else if (now - track.cross_ms > CROSS_FAULT_GRACE_MS) {
                finish(NAV_ERROR, NAV_TRACK_LOST);
                return;
            }
        } else {
            track.cross_fault = 0U;
        }
        float d_yaw = wrap(b.yaw - a.yaw);
        float frac = fmaxf(0.0f, fminf(1.0f, 1.0f - remaining / length));
        float heading_error = wrap(a.yaw + frac * d_yaw - track.status.yaw);
        if (fabsf(heading_error) > HEADING_GUARD_DEG) { finish(NAV_ERROR, NAV_TRACK_LOST); return; }
        float remaining_stop = distance_to_stop(index, fmaxf(remaining, 0.0f), b);
        float speed = fminf(b.speed, sqrtf(2.0f * ROUTE_DECEL_MM_S2 * remaining_stop));
        speed *= fmaxf(0.25f, 1.0f - fabsf(heading_error) / HEADING_GUARD_DEG);
        /* 超过软偏差先降速纠偏，只有到 90 mm 才判脱轨。 */
        float cross_abs = fabsf(cross);
        if (cross_abs > CROSS_SOFT_MM) {
            float cross_scale = 1.0f - (1.0f - CROSS_MIN_SCALE) *
                (cross_abs - CROSS_SOFT_MM) / (MAX_CROSS_MM - CROSS_SOFT_MM);
            speed *= fmaxf(CROSS_MIN_SCALE, cross_scale);
        }
        if (b.stop) speed = fminf(speed, 2.0f * fmaxf(0.0f, remaining));
        track.forward_speed += limit(speed - track.forward_speed,
                                     ROUTE_ACCEL_MM_S2 * CHASSIS_TASK_PERIOD_MS * 0.001f);
        float along = track.forward_speed, lateral = limit(CROSS_GAIN * cross, LATERAL_LIMIT_MM_S);
        if (b.stop && (remaining < 0.0f || error <= STOP_POS_MM)) along = limit(1.6f * remaining, 18.0f);
        float yaw = 2.8f * heading_error + d_yaw * along / length;
        if (b.stop && error <= STOP_POS_MM) { along = lateral = 0.0f; yaw = 2.8f * yaw_error; }
        output_world(ux * along - uy * lateral, uy * along + ux * lateral, yaw, out);
        return;
    }
    finish(NAV_ERROR, NAV_TRACK_LOST);
}
#endif
#endif

#if 1
void nav_track_update(uint32_t now, uint8_t allowed, uint8_t stopped, nav_output_t *out)
{
    *out = (nav_output_t){0};
    if (!nav_track_running()) return;
    if (!track.status.pose_valid || !raw_fresh(now)) { finish(NAV_ERROR, NAV_WAIT_POSE); return; }
    if (!allowed) { finish(NAV_ERROR, NAV_INHIBITED); return; }
    uint32_t elapsed = now - track.leg_start_ms;
    if (elapsed > track.leg_duration_ms + 15000U) {
        finish(NAV_ERROR, NAV_TIMED_OUT);
        return;
    }

    const float dt = CHASSIS_TASK_PERIOD_MS * 0.001f;
    if (pivot_leg()) {
        sample_t end = sample(track.leg_end_index);
        float dx = end.x - track.status.x;
        float dy = end.y - track.status.y;
        float yaw_error = wrap(end.yaw - track.status.yaw);
        float edge_dist = fminf(fminf(end.x, end.y),
                                fminf(FIELD_SIZE - end.x, FIELD_SIZE - end.y));
        float yaw_tolerance = edge_dist < 155.0f ? DOCK_YAW_DEG : STOP_YAW_DEG;
        uint8_t within_stop = (uint8_t)(fabsf(yaw_error) <= yaw_tolerance &&
            fabsf(track.yaw_rate_dps) <= NAV_YAW_SETTLE_RATE_DPS);
        track.status.index = track.leg_end_index;
        track.leg_end = 1U;
        track.forward_speed = 0.0f;

        if (within_stop) {
            if (track.stop_confirm < STOP_CONFIRM_FRAMES) ++track.stop_confirm;
        } else {
            track.stop_confirm = 0U;
        }
        if (within_stop && track.stop_confirm >= STOP_CONFIRM_FRAMES) {
            track.cmd_vx = track.cmd_vy = track.cmd_yaw = 0.0f;
            (void)complete_stopped_leg(now, stopped);
            return;
        }

        if (!track.yaw_control_active ||
            track.yaw_control_index != track.leg_end_index) {
            nav_yaw_control_reset(&track.yaw_control, end.yaw);
            track.yaw_control_index = track.leg_end_index;
            track.yaw_control_active = 1U;
        }
        float want_vx = limit(TIMED_POS_KP * dx, 40.0f);
        float want_vy = limit(TIMED_POS_KP * dy, 40.0f);
        track.cmd_vx += limit(want_vx - track.cmd_vx, CMD_ACCEL_MM_S2 * dt);
        track.cmd_vy += limit(want_vy - track.cmd_vy, CMD_ACCEL_MM_S2 * dt);
        track.cmd_yaw = nav_yaw_control_step(
            &track.yaw_control, track.status.yaw, track.yaw_rate_dps,
            track.raw.last_pose_ms,
            track.yaw_rate_valid ? track.yaw_rate_ms : 0U, dt);
        output_world(track.cmd_vx, track.cmd_vy, track.cmd_yaw, out);
        return;
    }

    timed_target_t target = timed_target(elapsed);
    if (pivot_end_segment()) {
        sample_t end = sample(track.leg_end_index);
        if (fabsf(wrap(end.yaw - track.status.yaw)) <= PIVOT_FINAL_DEG) {
            target.x = end.x;
            target.y = end.y;
            target.yaw = end.yaw;
            target.vx = target.vy = target.w = 0.0f;
            target.index = track.leg_end_index;
            target.at_end = 1U;
        }
    }
    track.status.index = target.index;
    float dx = target.x - track.status.x;
    float dy = target.y - track.status.y;
    float error = hypotf(dx, dy);
    float yaw_error = wrap(target.yaw - track.status.yaw);
    float edge_dist = fminf(fminf(target.x, target.y),
                            fminf(FIELD_SIZE - target.x, FIELD_SIZE - target.y));
    float pos_tolerance = edge_dist < 155.0f ? DOCK_POS_MM : STOP_POS_MM;
    float yaw_tolerance = edge_dist < 155.0f ? DOCK_YAW_DEG : STOP_YAW_DEG;
    if (target.at_end) {
        track.leg_end = 1U;
        track.forward_speed = 0.0f;
        uint8_t pivot_end = pivot_end_segment();
        uint8_t within_stop = (uint8_t)((pivot_end || error <= pos_tolerance) &&
            fabsf(yaw_error) <= yaw_tolerance);
        if (within_stop) {
            if (track.stop_confirm < STOP_CONFIRM_FRAMES) ++track.stop_confirm;
        } else {
            track.stop_confirm = 0U;
        }
        if (within_stop && track.stop_confirm >= STOP_CONFIRM_FRAMES) {
            (void)complete_stopped_leg(now, stopped);
            return;
        }
        track.status.at_stop = 0U;
        if (!pivot_end && error < 25.0f) {
            track.end_i_x = limit(track.end_i_x + dx * dt, TIMED_END_POS_I_LIMIT);
            track.end_i_y = limit(track.end_i_y + dy * dt, TIMED_END_POS_I_LIMIT);
        } else {
            track.end_i_x = track.end_i_y = 0.0f;
        }
        float want_vx = limit(TIMED_END_POS_KP * dx +
                              TIMED_END_POS_KI * track.end_i_x, 100.0f);
        float want_vy = limit(TIMED_END_POS_KP * dy +
                              TIMED_END_POS_KI * track.end_i_y, 100.0f);
        if (fabsf(yaw_error) < 4.0f) {
            track.end_i_yaw = limit(track.end_i_yaw + yaw_error * dt,
                                    TIMED_END_YAW_I_LIMIT);
        } else {
            track.end_i_yaw = 0.0f;
        }
        float want_yaw = TIMED_END_YAW_KP * yaw_error +
                         TIMED_END_YAW_KI * track.end_i_yaw -
                         TIMED_END_YAW_KD * track.yaw_rate_dps;
        if (fabsf(yaw_error) < YAW_DEADBAND_DEG &&
            fabsf(track.yaw_rate_dps) < YAW_STOP_RATE_DPS) {
            want_yaw = 0.0f;
        }
        want_yaw = limit(want_yaw, NAV_MAX_YAW_DEG_S);
        track.cmd_vx += limit(want_vx - track.cmd_vx, CMD_ACCEL_MM_S2 * dt);
        track.cmd_vy += limit(want_vy - track.cmd_vy, CMD_ACCEL_MM_S2 * dt);
        track.cmd_yaw += limit(want_yaw - track.cmd_yaw,
                               NAV_YAW_CMD_ACCEL_DPS2 * dt);
        output_world(track.cmd_vx, track.cmd_vy, track.cmd_yaw, out);
        return;
    }

    track.status.at_stop = 0U;
    track.settling = 0U;
    track.leg_end = 0U;
    if (error > MAX_CROSS_MM) {
        if (!track.cross_fault) {
            track.cross_fault = 1U;
            track.cross_ms = now;
        } else if (now - track.cross_ms > CROSS_FAULT_GRACE_MS) {
            finish(NAV_ERROR, NAV_TRACK_LOST);
            return;
        }
    } else {
        track.cross_fault = 0U;
    }

    float vx, vy;
    float feedforward = hypotf(target.vx, target.vy);
    if (feedforward > 5.0f) {
        float ux = target.vx / feedforward;
        float uy = target.vy / feedforward;
        float along_error = dx * ux + dy * uy;
        float along = fmaxf(0.0f, feedforward + TIMED_POS_KP * along_error);
        float cross_x = TIMED_CROSS_KP * (dx - ux * along_error);
        float cross_y = TIMED_CROSS_KP * (dy - uy * along_error);
        float cross = hypotf(cross_x, cross_y);
        if (cross > TIMED_LATERAL_LIMIT_MM_S) {
            float scale = TIMED_LATERAL_LIMIT_MM_S / cross;
            cross_x *= scale;
            cross_y *= scale;
        }
        vx = ux * along + cross_x;
        vy = uy * along + cross_y;
    } else {
        vx = target.vx + TIMED_POS_KP * dx;
        vy = target.vy + TIMED_POS_KP * dy;
    }
    float speed = hypotf(vx, vy);
    if (speed > NAV_MAX_SPEED_MM_S) {
        float scale = NAV_MAX_SPEED_MM_S / speed;
        vx *= scale;
        vy *= scale;
    }
    float feedforward_scale = 1.0f;
    float want_yaw = target.w * feedforward_scale +
                     TIMED_YAW_KP * yaw_error -
                     TIMED_YAW_KD * track.yaw_rate_dps;
    want_yaw = limit(want_yaw, NAV_MAX_YAW_DEG_S);
    track.cmd_vx += limit(vx - track.cmd_vx, CMD_ACCEL_MM_S2 * dt);
    track.cmd_vy += limit(vy - track.cmd_vy, CMD_ACCEL_MM_S2 * dt);
    track.cmd_yaw += limit(want_yaw - track.cmd_yaw,
                           NAV_YAW_CMD_ACCEL_DPS2 * dt);
    output_world(track.cmd_vx, track.cmd_vy, track.cmd_yaw, out);
}
#endif

void nav_track_cancel(void)
{
    if (nav_track_running() || track.status.state == NAV_READY || track.status.state == NAV_RECEIVING)
        finish(NAV_STOPPED, NAV_OK);
}
uint8_t nav_track_running(void) { return track.status.state == NAV_RUNNING; }
void nav_track_snapshot(nav_snapshot_t *out) { *out = track.status; }
#ifdef TEST_RK_DMA_QUEUE
void nav_track_yaw_debug(nav_yaw_control_debug_t *out)
{
    nav_yaw_control_debug(&track.yaw_control, out);
}
#endif
