#include "ops9_control.h"
#include "app_config.h"
#include "calibration.h"
#include "usart.h"
#include <math.h>
#include <string.h>

/* The sample, validated angle and command service share a foreground tick.
 * Thus each angle consumes an entire prefix. Projections never pop data.
 * A slot stores one ms of signed Q8 pulses and a Q30 radian increment.
 * 350 * 65535 * 256 * 2^30 fits int64_t. */
#define ONE 1073741824
#define INV_ONE (1.0f / (float)ONE)
#define TAU (2.0f * OPS9_PI)
typedef struct { int32_t a, b, rate; } interval_t;
typedef struct { int64_t ca, cb, sa, sb; } sums_t;
typedef struct {
    sums_t sum;
    int32_t c, s, cos_tail_q32, sin_q32, arc_tail_q32, previous;
} gyro_run_t;
typedef struct { float x, y; } xy_t;

static interval_t pending_wheels[OPS9_BRIDGE_MS];
_Static_assert(sizeof(interval_t) == 12U && OPS9_BRIDGE_MS >= 350U, "replay budget");
static uint16_t pending, epoch_id;
static gyro_run_t preview;
static int64_t pending_angle;
static uint32_t last_tick;
static uint8_t ops9_direction, valid, degraded, loaded, hold, rate_history, moving;
static const IMU_para_t *sensor;
static ops9_cal_t geometry;
static float ax, bx, ay, by;
static xy_t lever, confirmed, residual;
static int32_t origin_x, origin_y, yaw_turns;
static float yaw_origin, yaw_left, epoch_yaw;
static ops_position_t held;

static void rotate_direction(float *x, float *y)
{
    float a = *x, b = *y;
    if (ops9_direction == 0U) { *x = -a; *y = -b; }
    else if (ops9_direction == 1U) { *x = -b; *y = a; }
    else if (ops9_direction == 3U) { *x = b; *y = -a; }
}

static void configure_solver(void)
{
    float a = geometry.alpha[0], b = geometry.alpha[1];
    float m = TAU * OPS9_WHEEL_RADIUS_M / (256.0f * OPS9_ENCODER_PULSES * sinf(b - a));
    ax = m * geometry.scale[0] * sinf(b);
    bx = -m * geometry.scale[1] * sinf(a);
    ay = -m * geometry.scale[0] * cosf(b);
    by = m * geometry.scale[1] * cosf(a);
    rotate_direction(&ax, &ay);
    rotate_direction(&bx, &by);
    /* v9/R11: convert solver X to forward in the body frame before yaw. */
    ax = -ax;
    bx = -bx;
    lever.x = geometry.lx;
    lever.y = geometry.ly;
    rotate_direction(&lever.x, &lever.y);
}

/* l is O->P in forward/left axes. Recover O by adding (R0 - R1) l. */
static xy_t lever_delta(float start, float end)
{
    xy_t d = {0};
    if ((lever.x != 0.0f || lever.y != 0.0f) && start != end)
    {
        float c = cosf(start) - cosf(end), s = sinf(start) - sinf(end);
        d.x = c * lever.x - s * lever.y;
        d.y = s * lever.x + c * lever.y;
    }
    return d;
}

static xy_t world_add(xy_t p, float dx, float dy, float yaw)
{
    float c = cosf(yaw), s = sinf(yaw);
    p.x += dx * c - dy * s;
    p.y += dx * s + dy * c;
    return p;
}

static float sinc_half(float d)
{
    float q = d * d;
    if (q > 0.25f) return sinf(0.5f * d) / (0.5f * d);
    return 1.0f - q * (1.0f / 24.0f) + q * q * (1.0f / 1920.0f)
                - q * q * q * (1.0f / 322560.0f);
}

static inline int32_t rounded30(int64_t p)
{
    return (int32_t)((p + (1LL << 29)) >> 30);
}

/* Moving a small Q30 factor to Q32 preserves ties and puts the
 * rounded result in the high word. |small| <= 0.07 radians in Q30. */
static inline int32_t rounded32(int64_t p)
{
    return (int32_t)((p + (1LL << 31)) >> 32);
}

static inline int32_t small_mul30(int32_t a, int32_t small)
{
    return rounded32((int64_t)a * (small * 4));
}

static void reset_run(gyro_run_t *g)
{
    g->sum = (sums_t){0};
    g->c = ONE;
    g->s = 0;
    g->previous = INT32_MAX;
}

static inline void add_pulses(sums_t *sum, const interval_t *w, int32_t c, int32_t s)
{
    sum->ca += (int64_t)w->a * c;
    sum->cb += (int64_t)w->b * c;
    sum->sa += (int64_t)w->a * s;
    sum->sb += (int64_t)w->b * s;
}

/* tan(d/2)/(d/2) = 1 + tail. The small positive tail fits signed
 * Q32. This equals rounded30(x*(ONE+tail_q30)) bit for bit, with the
 * fractional product in the low half of a native long multiply. */
static inline int32_t arc_weight(int32_t x, int32_t tail_q32)
{
    return x + rounded32((int64_t)x * tail_q32);
}

/* Integrate a varying gyro history one millisecond at a time. The
 * midpoint phasor times sinc(d/2) equals the endpoint average times
 * tan(d/2)/(d/2). For replay, |d| <= 0.035 + pi/90. */
#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
static inline void gyro_step(gyro_run_t *g, const interval_t *w, int32_t d)
{
    int32_t c = g->c, s = g->s, nc, ns;
    if (d != g->previous)
    {
        /* The squares are nonnegative. Share the second and fourth
         * order terms across sin, cos and the midpoint weight. */
        uint32_t q = (uint32_t)small_mul30(d, d);
        uint32_t q4 = (uint32_t)small_mul30((int32_t)q, (int32_t)q);
        /* |d| < .07 makes q4 < 26000. Ceil(2^22/120) and ceil(2^20/24)
         * give exact quotients on [0,65535] with just 32-bit products.
         * The errors in the numerators are 56*q4 and 8*q4, each below
         * the respective power of two, even at UINT16_MAX. */
        int32_t q6 = (int32_t)(q / 6U);
        int32_t q4_120 = (int32_t)((q4 * 34953U) >> 22);
        int32_t q4_24 = (int32_t)((q4 * 43691U) >> 20);
        g->cos_tail_q32 = 4 * (q4_24 - (int32_t)(q >> 1));
        g->sin_q32 = 4 * (d + small_mul30(d, q4_120 - q6));
        g->arc_tail_q32 = 4 * ((q6 >> 1) + q4_120);
        g->previous = d;
    }
    /* The unit term of cos(d) is exact. Only its tail and sin(d)
     * enter the two rounded products, algebraically identical to Q30. */
    nc = c + rounded32((int64_t)c * g->cos_tail_q32 - (int64_t)s * g->sin_q32);
    ns = s + rounded32((int64_t)s * g->cos_tail_q32 + (int64_t)c * g->sin_q32);
    add_pulses(&g->sum, w, arc_weight(c + ((nc - c) >> 1), g->arc_tail_q32),
                           arc_weight(s + ((ns - s) >> 1), g->arc_tail_q32));
    g->c = nc;
    g->s = ns;
}

/* Constant endpoint-interpolated motion. Apply the common half-step
 * rotation and sinc exactly once, after accumulating both pulse trains. */
static sums_t sum_run(float rate)
{
    int32_t c = ONE, s = 0;
    int32_t dc = (int32_t)(cosf(rate) * (float)ONE);
    int32_t ds = (int32_t)(sinf(rate) * (float)ONE);
    sums_t sum = {0};
    uint32_t i;
    for (i = 0U; i < pending; ++i)
    {
        int32_t nc = rounded30((int64_t)c * dc - (int64_t)s * ds);
        int32_t ns = rounded30((int64_t)s * dc + (int64_t)c * ds);
        add_pulses(&sum, &pending_wheels[i], c, s);
        c = nc;
        s = ns;
    }
    return sum;
}

static xy_t displacement(const sums_t *sum, float half_step)
{
    /* R(yaw0) R(phi) acts on the forward/left columns for both paths. */
    float ca = (float)sum->ca * INV_ONE, cb = (float)sum->cb * INV_ONE;
    float sa = (float)sum->sa * INV_ONE, sb = (float)sum->sb * INV_ONE;
    float x = ax * ca + bx * cb - ay * sa - by * sb;
    float y = ay * ca + by * cb + ax * sa + bx * sb;
    float m = sinc_half(half_step);
    return world_add((xy_t){0}, x * m, y * m, yaw_left + yaw_origin + 0.5f * half_step);
}

static void clear_history(void)
{
    pending = moving = 0U;
    rate_history = 1U;
    pending_angle = 0;
    reset_run(&preview);
}

static float sensor_rate(void)
{
    if (!sensor->rate_available || sensor->zupt) return 0.0f;
    return (sensor->gyro_z_dps - sensor->gyro_z_bias_dps) * (0.001f * OPS9_RAD_PER_DEG);
}

static void append_interval(int32_t a, int32_t b, int32_t rate)
{
    interval_t *w = &pending_wheels[pending++];
    w->a = a;
    w->b = b;
    w->rate = rate;
    pending_angle += rate;
    if (a || b) moving = 1U;
    gyro_step(&preview, w, rate);
}

static uint8_t append_wheels(const wheel_sample_t *sample, uint32_t dt)
{
    int32_t a = sample->count[0], b = sample->count[1];
    int32_t rate = (int32_t)(sensor_rate() * (float)ONE);
    if (!dt || dt > OPS9_BRIDGE_MS - pending ||
        a < -65535 || a > 65535 || b < -65535 || b > 65535) return 0U;
    rate_history &= sensor->rate_available;
    a *= 256;
    b *= 256;
    if (dt == 1U) append_interval(a, b, rate);
    else
    {
        /* A late poll supplies one aggregate. Split it uniformly, without
         * losing the remainder or fabricating extra net pulses. */
        int32_t n;
        for (n = (int32_t)dt; n > 0; --n)
        {
            int32_t da = a / n, db = b / n;
            append_interval(da, db, rate);
            a -= da;
            b -= db;
        }
    }
    return 1U;
}

static void integrate_wheels(float right)
{
    int32_t wraps = 0;
    /* A 2000 dps gyro can reach a half turn in just 90 ms. Select
     * the turn count independently of the stream degradation limit. */
    uint8_t history = (uint8_t)(rate_history && pending >= 90U);
    float measured = history ? (float)pending_angle * INV_ONE : 0.0f;
    float delta = right - yaw_left;
    while (delta - measured > OPS9_PI) { delta -= TAU; --wraps; }
    while (delta - measured < -OPS9_PI) { delta += TAU; ++wraps; }
    if (moving)
    {
        float rate = (delta - measured) / (float)pending;
        xy_t step, next;
        if (history)
        {
            int32_t correction = (int32_t)(rate * (float)ONE);
            gyro_run_t run;
            uint32_t i;
            reset_run(&run);
            for (i = 0; i < pending; ++i)
            {
                const interval_t *w = &pending_wheels[i];
                gyro_step(&run, w, w->rate + correction);
            }
            step = displacement(&run.sum, 0.0f);
        }
        else
        {
            sums_t sum = sum_run(rate);
            step = displacement(&sum, rate);
        }
        /* Compensated summation for long integrations. */
        step.x -= residual.x;
        step.y -= residual.y;
        next.x = confirmed.x + step.x;
        next.y = confirmed.y + step.y;
        residual.x = (next.x - confirmed.x) - step.x;
        residual.y = (next.y - confirmed.y) - step.y;
        confirmed = next;
    }
    yaw_turns += wraps;
    yaw_left = right;
    clear_history();
}

static int32_t sat32(int64_t x)
{
    if (x >= INT32_MAX) return INT32_MAX;
    return x <= INT32_MIN ? INT32_MIN : (int32_t)x;
}

static int32_t coordinate(int32_t origin, float metres)
{
    float cmm = metres * 100000.0f;
    if (cmm >= 4294967296.0f) return INT32_MAX;
    if (cmm <= -4294967296.0f) return INT32_MIN;
    return sat32((int64_t)origin + (int64_t)(cmm + (cmm < 0.0f ? -0.5f : 0.5f)));
}

void Control_position(ops_position_t *position)
{
    float yaw = yaw_left + yaw_origin + (float)pending_angle * INV_ONE;
    float md = yaw * (1000.0f * OPS9_DEG_PER_RAD);
    xy_t offset = lever_delta(epoch_yaw, yaw);
    if (hold) { *position = held; return; }
    if (moving)
    {
        xy_t d = displacement(&preview.sum, 0.0f);
        offset.x += d.x;
        offset.y += d.y;
    }
    position->x_cmm = coordinate(origin_x, confirmed.x + offset.x);
    position->y_cmm = coordinate(origin_y, confirmed.y + offset.y);
    position->yaw_mdeg = sat32((int64_t)yaw_turns * 360000 +
                               (int32_t)(md + (md < 0.0f ? -0.5f : 0.5f)));
}

static void rebase(int32_t x, int32_t y, int32_t yaw)
{
    float base = sensor->yaw;
    if (sensor->age_ms && sensor->rate_available && !sensor->zupt)
    {
        /* Reuse the actual gyro integral. Extrapolating the last rate over
         * the whole interval is wrong after a reversal or a second zero. */
        if (valid && rate_history) base = yaw_left + (float)pending_angle * INV_ONE;
        else base += sensor_rate() * (float)sensor->age_ms;
        while (base > OPS9_PI) base -= TAU;
        while (base < -OPS9_PI) base += TAU;
    }
    Encoder_reset_accum();
    clear_history();
    confirmed = residual = (xy_t){0};
    origin_x = x;
    origin_y = y;
    yaw_left = base;
    /* Reduce in integer units before converting. This keeps even signed
     * wire extrema precise to a millidegree without summing whole turns. */
    if (!yaw)
    {
        yaw_origin = -base;
        yaw_turns = 0;
        epoch_yaw = 0.0f;
    }
    else
    {
        yaw_turns = yaw / 360000;
        yaw_origin = (float)(yaw % 360000) * (OPS9_RAD_PER_DEG / 1000.0f) - base;
        while (yaw_origin > OPS9_PI) { yaw_origin -= TAU; ++yaw_turns; }
        while (yaw_origin < -OPS9_PI) { yaw_origin += TAU; --yaw_turns; }
        epoch_yaw = yaw_left + yaw_origin;
    }
    hold = 0U;
    valid = 1U;
}

/* Single foreground writer. ISR-visible changes are limited to the
 * short encoder snapshot. Never touch any IMU filter or validity state. */
void Control_zero_pose(int32_t x_cmm, int32_t y_cmm, int32_t yaw_mdeg)
{
    uint32_t mask = Serial_lock();
    rebase(x_cmm, y_cmm, yaw_mdeg);
    if (++epoch_id == 0U) epoch_id = 1U;
    Serial_unlock(mask);
}

void Control_set_cal(const ops9_cal_t *cal, uint8_t persisted)
{
    ops_position_t p;
    Control_position(&p);
    geometry = *cal;
    loaded = persisted;
    configure_solver();
    Control_zero_pose(p.x_cmm, p.y_cmm, p.yaw_mdeg);
}

void Control_init(uint8_t direction)
{
    loaded = Cal_load(&geometry);
    ops9_direction = direction;
    configure_solver();
    epoch_id = valid = hold = 0U;
    degraded = 1U;
    origin_x = origin_y = yaw_turns = 0;
    yaw_left = yaw_origin = epoch_yaw = 0.0f;
    confirmed = residual = (xy_t){0};
    clear_history();
}

void Control_hold(void)
{
    Control_position(&held);
    valid = 0U;
    hold = degraded = 1U;
}

void Control_tick(uint32_t now, const wheel_sample_t *wheel, const IMU_para_t *imu)
{
    uint32_t dt = now - last_tick;
    uint32_t gap = imu->heading_gap_ms, slack = gap / 2U;
    last_tick = now;
    sensor = imu;
    if (slack < 5U) slack = 5U;
    degraded = (uint8_t)(!imu->frame_valid || imu->age_ms > OPS9_DEGRADED_MS ||
        (gap && imu->age_ms > gap + slack));
    if (imu->busy)
    {
        if (!wheel->quiet) hold = 0U;
        return;
    }
    if (!epoch_id)
    {
        if (imu->fresh) Control_zero_pose(0, 0, 0);
        return;
    }
    if (hold)
    {
        if (!wheel->quiet) hold = 0U;
        else if (imu->fresh) rebase(held.x_cmm, held.y_cmm, held.yaw_mdeg);
        return;
    }
    if (!valid) return;
    if (!append_wheels(wheel, dt) ||
        (pending > OPS9_ODOM_MAX_YAW_GAP_MS && !imu->rate_available))
    {
        valid = 0U; /* Do not claim recovery of a missing wheel trajectory. */
        return;
    }
    if (imu->fresh) integrate_wheels(imu->yaw);
}

const ops9_cal_t *Control_get_cal(void) { return &geometry; }
uint16_t Control_epoch(void) { return epoch_id; }
uint16_t Control_flags(void)
{
    return (uint16_t)((valid ? POSE_VALID : 0U) |
                      ((degraded || !valid) ? DEGRADED : 0U) |
                      (loaded ? CAL_LOADED_FLASH : 0U));
}
