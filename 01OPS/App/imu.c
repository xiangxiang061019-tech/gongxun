#include "imu.h"
#include "app_config.h"
#include "usart.h"
#include <string.h>

#define IMU_FRAME_LEN 11U
static IMU_para_t imu_para;
static uint8_t imu_frame[IMU_FRAME_LEN], imu_frame_length;
static uint8_t angle_received, wheels_quiet;
static uint32_t gyro_serial;

/* Same two states as the SI model in app_config.h. On the M3, modular
 * phase arithmetic replaces software float wrap and division. A full turn
 * is 2^32, so each signed 0x53 code maps to exactly 65536 phase units.
 * P is still in SI (rad^2, rad^2/s, rad^2/s^2), in units of 1e-14.
 * The auxiliary gyro filter uses Q20 deg/s and variance units of 1e-8.
 * Only the quantities needed for wire output are converted to float. */
#define RAD_PER_PHASE (OPS9_PI / 2147483648.0f)
#define PHASE(code) ((uint32_t)(uint16_t)(code) << 16)
#define B53_LIMIT ((int32_t)(OPS9_B53_MAX_RAD_S / RAD_PER_PHASE))
#define B52_LIMIT ((int32_t)(OPS9_B52_MAX_DPS * 1048576.0f))
#define K_ONE (1UL << 26)
#define P_FLOOR 1000U

typedef struct {
    uint32_t theta, anchor, correction;
    int32_t b53, b52;
    uint64_t p00, p01, p11;
    uint32_t p52;
    int16_t raw_code, rate_ref, gyro_code;
    uint32_t candidate_ms, enter_ms, ref_ms, used_gyro;
    uint8_t seeded, candidate, locked, rate_ready;
} drift_filter_t;
static drift_filter_t filter;

/* A valid 0.20 dps window can contain at most four different 16-bit
 * gyro codes (LSB = 2000/32768 dps). Track their last occurrences. */
typedef struct { uint32_t tick; int16_t code; } gyro_bin_t;
static gyro_bin_t gyro_bins[4];
static uint8_t gyro_bins_used, gyro_quiet;
static uint8_t pp_candidate;
static uint32_t pp_since;

static void clear_pp(void)
{
    pp_candidate = imu_para.still_pp = 0U;
}

static int32_t clamp_bias(int32_t x, int32_t limit)
{
    if (x > limit) return limit;
    return x < -limit ? -limit : x;
}

static void publish_drift(void)
{
    imu_para.b_53 = (float)filter.b53 * RAD_PER_PHASE;
    imu_para.gyro_z_bias_dps = (float)filter.b52 * (1.0f / 1048576.0f);
    imu_para.zupt = filter.locked;
}

static void reset_drift(void)
{
    memset(&filter, 0, sizeof(filter));
    filter.p52 = OPS9_R_GZ;
    filter.p00 = OPS9_P0_THETA;
    filter.p11 = OPS9_P0_BIAS;
    publish_drift();
    gyro_bins_used = gyro_quiet = 0U;
    clear_pp();
}

static void leave_zupt(void)
{
    /* Transfer the constraint from the LAST static sample, never the
     * first moving or collision frame, to the propagation state. */
    if (filter.locked) filter.theta = filter.correction;
    filter.locked = filter.candidate = filter.rate_ready = 0U;
    imu_para.zupt = 0U;
}

static uint8_t gyro_range_ok(int16_t raw, uint32_t now)
{
    uint8_t i = 0U, index = 4U;
    while (i < gyro_bins_used)
    {
        int32_t diff;
        if ((uint32_t)(now - gyro_bins[i].tick) >= OPS9_ZUPT_ENTER_MS)
        {
            --gyro_bins_used;
            gyro_bins[i] = gyro_bins[gyro_bins_used];
            continue;
        }
        diff = (int32_t)raw - gyro_bins[i].code;
        if (diff == 0) index = i;
        if ((diff < 0 ? -diff : diff) >
            (int32_t)(OPS9_ZUPT_PP_DPS * 32768.0f / OPS9_IMU_GYRO_RATE_DPS))
        {
            gyro_bins_used = 1U;
            gyro_bins[0].tick = now;
            gyro_bins[0].code = raw;
            return 0U;
        }
        ++i;
    }
    if (index == 4U)
    {
        if (gyro_bins_used == 4U) return 0U;
        index = gyro_bins_used++;
        gyro_bins[index].code = raw;
    }
    gyro_bins[index].tick = now;
    return 1U;
}

static void receive_gyro(int16_t code, uint32_t now)
{
    int32_t residual;
    uint8_t in_range;
    if (imu_para.rate_available == 0U || (uint32_t)(now - imu_para.gyro_tick) > OPS9_ODOM_MAX_YAW_GAP_MS)
    {
        leave_zupt();
        clear_pp();
        gyro_bins_used = 0U;
    }
    imu_para.gyro_z_dps = (float)code * (OPS9_IMU_GYRO_RATE_DPS / 32768.0f);
    imu_para.gyro_tick = now;
    imu_para.rate_available = 1U;
    ++gyro_serial;
    filter.gyro_code = code;
    /* Sample the shared rolling range once. A DC bias can reject ZUPT
     * without invalidating a continuous low-noise calibration window. */
    in_range = gyro_range_ok(code, now);
    if (!wheels_quiet || !in_range) clear_pp();
    else if (!pp_candidate)
    {
        pp_candidate = 1U;
        pp_since = now;
    }
    residual = (int32_t)code * 64000 - filter.b52;
    if (residual < 0) residual = -residual;
    gyro_quiet = (uint8_t)(in_range != 0U &&
        (filter.locked ? residual <= (int32_t)(OPS9_ZUPT_EXIT_DPS * 1048576.0f) :
                         residual < (int32_t)(OPS9_ZUPT_ENTER_DPS * 1048576.0f)));
    if (gyro_quiet == 0U) leave_zupt();
}

/* One 0x53 LSB in 10 ms looks like 0.549 deg/s. At high rates use the
 * preceding resolved angle (>=60 ms baseline) and reject any intervening
 * displacement larger than the rate bound plus one quantization interval.
 * At normal 10 Hz this is exactly the adjacent-sample derivative. */
static uint8_t angle_quiet(int16_t raw, uint32_t now, uint32_t gap)
{
    uint32_t span, limit;
    int32_t delta;
    if (gap >= 60U || !filter.rate_ready)
    {
        filter.ref_ms = imu_para.last_update_tick;
        filter.rate_ref = filter.raw_code;
        filter.rate_ready = 1U;
    }
    if (gap < 60U)
    {
        /* A sudden step between two high-rate samples must not be
         * hidden by opposite motion elsewhere in the resolved window. */
        int32_t step = (int16_t)(raw - filter.raw_code);
        uint32_t magnitude = (uint32_t)(step < 0 ? -step : step);
        if (magnitude * 5625U >= gap * (uint32_t)(OPS9_ZUPT_ENTER_DPS * 1024.0f) + 5625U)
            return 0U;
    }
    span = now - filter.ref_ms;
    delta = (int16_t)(raw - filter.rate_ref);
    if (delta < 0) delta = -delta;
    /* |delta| * 360000 / 65536 < 0.25 * span_ms, divided by 64. */
    limit = span * (uint32_t)(OPS9_ZUPT_ENTER_DPS * 1024.0f);
    if (span < 60U) limit += 5625U;
    else { filter.rate_ref = raw; filter.ref_ms = now; }
    return (uint8_t)((uint32_t)delta * 5625U < limit);
}

/* Nonnegative P01 is invariant under both prediction and this scalar
 * observation. 32x32 -> 64 products map to UMULL on Cortex-M3. */
static uint64_t times_dt(uint64_t x, uint32_t dt_q32)
{
    return (x >> 32) * dt_q32 +
           (((uint64_t)(uint32_t)x * dt_q32 + 0x80000000ULL) >> 32);
}

static int32_t phase_step(uint32_t ms)
{
    /* |b53| <= 0.25 dps and ms <= 350. The product fits signed 32-bit. */
    int32_t numerator = filter.b53 * (int32_t)ms;
    return (numerator + (numerator < 0 ? -500 : 500)) / 1000;
}

static void eskf_predict(uint32_t ms)
{
    const uint32_t dt = ms * 4294967U; /* Q32 seconds, relative error < 7e-8 */
    const uint64_t dp = times_dt(filter.p11, dt);
    filter.theta += (uint32_t)phase_step(ms);
    /* P00 += dt*(2*P01 + dt*P11) + Qtheta*dt, P01 += dt*P11. */
    filter.p00 += times_dt(2U * filter.p01 + dp, dt) + OPS9_Q_THETA_MS * ms;
    filter.p01 += dp;
    filter.p11 += OPS9_Q_BIAS_MS * ms;
    /* Preserve SPD under arbitrarily long dead reckoning. Far beyond
     * useful angle uncertainty, renormalize all three elements together. */
    if (filter.p00 >= (1ULL << 60))
    {
        filter.p00 >>= 1;
        filter.p01 >>= 1;
        filter.p11 = (filter.p11 >> 1) + P_FLOOR;
    }
    if (filter.p52 < 0x7fffffffU) filter.p52 += OPS9_Q_GYRO_MS * ms;
}

static int32_t gain_signed(uint32_t k, int32_t x)
{
    const int64_t product = (int64_t)x * k;
    return (int32_t)((product + (int64_t)(K_ONE / 2U)) >> 26);
}

static uint64_t gain_unsigned(uint32_t k, uint64_t x)
{
    return (x * k + K_ONE / 2U) >> 26;
}

/* S is >= 4,000,000 (gyro) or >= 27,400,000 (angle) in the
 * respective variance units. One native UDIV and a Newton refinement
 * compute round(2^53/S), avoiding two long-division library calls.
 * Use a 15..18-bit denominator for the initial estimate. */
/* 2^53 / s fits uint32_t only for s > 2^21. After normalizing
 * the angle denominator in steps of 8, the minimum is 2^26. */
_Static_assert(OPS9_R_ZUPT > (1U << 21) && OPS9_R_GZ > (1U << 21),
               "reciprocal53 denominator too small");
_Static_assert(OPS9_R_GZ < (1U << 30), "p52 + R must fit");
static uint32_t reciprocal53(uint32_t s)
{
    const uint32_t seed = s >= (1U << 26) ?
        (UINT32_MAX / ((s >> 12) + 1U)) << 9 :
        (UINT32_MAX / ((s >> 8) + 1U)) << 13;
    const uint32_t product = (uint32_t)(((uint64_t)s * seed + (1U << 23)) >> 24);
    return (uint32_t)(((uint64_t)seed * ((1U << 30) - product) + (1U << 28)) >> 29);
}

static uint32_t ratio26(uint64_t x, uint32_t reciprocal)
{
    return (uint32_t)((x * reciprocal + (1U << 26)) >> 27);
}

static void eskf_update(int32_t nu)
{
    /* Q26 gains. Share S=P00+R between both states. Normalize very
     * long-motion priors before computing K0=P00/S and K1=P01/S. */
    const uint32_t r = OPS9_R_ZUPT;
    uint64_t s = filter.p00 + r, a = filter.p00, b = filter.p01;
    uint32_t inv_s, k0, k1;
    while (s >= (1ULL << 29)) { s >>= 3; a >>= 3; b >>= 3; }
    inv_s = reciprocal53((uint32_t)s);
    k0 = ratio26(a, inv_s);
    k1 = ratio26(b, inv_s);
    if (k0 > K_ONE) k0 = K_ONE;
    const uint32_t u = K_ONE - k0;
    const uint64_t reduction = gain_unsigned(k1, filter.p01);
    filter.theta += (uint32_t)gain_signed(k0, nu);
    filter.b53 = clamp_bias(filter.b53 + gain_signed(k1, nu), B53_LIMIT);
    /* Joseph: u*u*P00 + K0*K0*R. Keep the small innovation noise term. */
    filter.p00 = gain_unsigned(u, gain_unsigned(u, filter.p00)) +
                 gain_unsigned(k0, gain_unsigned(k0, r));
    filter.p01 = gain_unsigned(u, filter.p01);
    filter.p11 = filter.p11 > reduction + P_FLOOR ? filter.p11 - reduction : P_FLOOR;
    if (filter.used_gyro != gyro_serial)
    {
        const uint32_t rg = OPS9_R_GZ;
        const uint32_t k = ratio26(filter.p52, reciprocal53(filter.p52 + rg));
        const int32_t innovation = (int32_t)filter.gyro_code * 64000 - filter.b52;
        filter.b52 = clamp_bias(filter.b52 + gain_signed(k, innovation), B52_LIMIT);
        filter.p52 = (uint32_t)gain_unsigned(k, rg);
        filter.used_gyro = gyro_serial;
    }
    ++imu_para.zupt_updates;
}

static void update_drift(int16_t code, uint32_t now)
{
    const uint32_t raw = PHASE(code);
    const uint32_t gap = now - imu_para.last_update_tick;
    if (filter.seeded && gap)
    {
        uint8_t quiet = (uint8_t)(gap <= 250U && wheels_quiet && gyro_quiet &&
            imu_para.rate_available && (uint32_t)(now - imu_para.gyro_tick) <= OPS9_ODOM_MAX_YAW_GAP_MS &&
            angle_quiet(code, now, gap));
        if (!quiet) leave_zupt();
        if (gap <= 250U) eskf_predict(gap);
        else if (gap <= OPS9_BRIDGE_MS)
        {
            eskf_predict(gap / 2U);
            eskf_predict(gap - gap / 2U);
        }
        else
        {
            /* !quiet already released ZUPT. Keep the last correction and
             * biases, break stale correlations and reopen the priors.
             * No phase extrapolation across an unobservable gap. */
            if (filter.p00 < OPS9_P0_THETA) filter.p00 = OPS9_P0_THETA;
            if (filter.p11 < OPS9_P0_BIAS) filter.p11 = OPS9_P0_BIAS;
            filter.p01 = 0U;
            filter.p52 = OPS9_R_GZ;
        }
        if (quiet && !filter.candidate)
        {
            filter.candidate = 1U;
            filter.candidate_ms = now;
        }
        if (filter.candidate && !filter.locked &&
            (uint32_t)(now - filter.candidate_ms) >= OPS9_ZUPT_ENTER_MS)
        {
            filter.anchor = raw - filter.theta;
            filter.enter_ms = now;
            filter.locked = 1U;
            /* Old absolute heading uncertainty is common to both ends of
             * the new relative measurement. Carry b53 and its P11 forward. */
            filter.p00 = OPS9_P0_THETA;
            filter.p01 = 0U;
        }
        if (filter.locked)
        {
            const int32_t nu = (int32_t)(raw - filter.anchor - filter.theta);
            const int32_t limit = (int32_t)(OPS9_ZUPT_INNOV_RAD / RAD_PER_PHASE);
            if (nu < -limit || nu > limit)
            {
                leave_zupt();
                filter.theta += (uint32_t)phase_step(gap);
            }
            else if ((uint32_t)(now - filter.enter_ms) >= OPS9_ZUPT_SETTLE_MS)
                eskf_update(nu);
        }
    }
    else if (!gap && code != filter.raw_code) leave_zupt();
    filter.raw_code = code;
    filter.seeded = 1U;
    /* The posterior drives the next innovation. Inject the exact static
     * constraint into correction and transfer it at release. Both modes
     * use the same modular phase difference for the reported yaw. */
    filter.correction = filter.locked ? raw - filter.anchor : filter.theta;
    imu_para.yaw = (float)(int32_t)(raw - filter.correction) * RAD_PER_PHASE;
    publish_drift();
}

static void receive_angle(int16_t code, uint32_t now)
{
    uint32_t gap = now - imu_para.last_update_tick;
    update_drift(code, now);
    if (!angle_received) imu_para.heading_gap_ms = 0U;
    else if (gap) imu_para.heading_gap_ms = (uint16_t)(gap > UINT16_MAX ? UINT16_MAX : gap);
    imu_para.last_update_tick = now;
    ++imu_para.frame_count;
    angle_received = imu_para.fresh = 1U;
}

static void IMU_receive_byte(uint8_t byte, uint32_t tick_ms)
{
    uint8_t i, sum = 0U;
    if (imu_frame_length == 0U && byte != 0x55U) return;
    imu_frame[imu_frame_length++] = byte;
    if (imu_frame_length < IMU_FRAME_LEN) return;
    for (i = 0U; i < IMU_FRAME_LEN - 1U; ++i) sum = (uint8_t)(sum + imu_frame[i]);
    if (sum == imu_frame[IMU_FRAME_LEN - 1U] && imu_frame[1] >= 0x50U && imu_frame[1] <= 0x5FU)
    {
        int16_t code = (int16_t)((uint16_t)imu_frame[6] | ((uint16_t)imu_frame[7] << 8));
        if (imu_frame[1] == 0x52U) receive_gyro(code, tick_ms);
        else if (imu_frame[1] == 0x53U) receive_angle(code, tick_ms);
        imu_frame_length = 0U;
        return;
    }
    ++imu_para.frame_error_count;
    for (i = 1U; i < IMU_FRAME_LEN && imu_frame[i] != 0x55U; ++i) { }
    imu_frame_length = (uint8_t)(IMU_FRAME_LEN - i);
    memmove(imu_frame, imu_frame + i, imu_frame_length);
}


void IMU_discard_rx(void)
{
    Serial_reset_rx(SENSOR);
    imu_frame_length = 0U;
}

/* Each transfer is a separate DMA transaction. Time gaps are measured
 * from observed completion. An error on exit replays unlock + stop.
 * This state machine can be entered only by the explicit bias command. */
enum { UNLOCK_START, START, UNLOCK_STOP, STOP, RESET_Z, FINISH };
static const uint8_t writes[][5] = {
    {0xFF, 0xAA, 0x69, 0x88, 0xB5}, {0xFF, 0xAA, 0x48, 1, 0},
    {0xFF, 0xAA, 0x69, 0x88, 0xB5}, {0xFF, 0xAA, 0x48, 0, 0},
    {0xFF, 0xAA, 0x76, 0, 0}
};
#define CAL_RETRY_LIMIT 5U
static uint8_t phase, cal_retries;
static uint32_t deadline;
enum { READY, SENDING, SENT, FAILED };
static volatile uint8_t tx_status;

void IMU_tx_complete(uint8_t ok)
{
    tx_status = ok ? SENT : FAILED;
}

void IMU_cal_begin(uint32_t now)
{
    leave_zupt();
    clear_pp();
    cal_retries = 0U;
    imu_para.busy = 1U;
    imu_para.gyro_valid = imu_para.frame_valid = angle_received = imu_para.rate_available = 0U;
    imu_para.age_ms = UINT16_MAX;
    deadline = now;
    tx_status = READY;
    phase = UNLOCK_START;
}

static void cal_end(void)
{
    tx_status = READY;
    IMU_discard_rx();
    reset_drift();
    imu_para.busy = 0U;
}

static void cal_service(uint32_t now)
{
    if (tx_status == SENDING) return;
    if (tx_status == SENT || tx_status == FAILED)
    {
        if (tx_status == SENT)
        {
            ++phase;
            deadline = now + (phase == UNLOCK_STOP ?
                OPS9_IMU_HW_BIAS_CAL_MS : OPS9_IMU_COMMAND_GAP_MS);
        }
        else
        {
            /* One budget per command: successful unlocks must never
             * replenish it if the following START or STOP always fails. */
            if (cal_retries >= CAL_RETRY_LIMIT)
            {
                cal_end();
                return;
            }
            ++cal_retries;
            if (phase == START) phase = UNLOCK_START;
            if (phase == STOP) phase = UNLOCK_STOP;
            deadline = now + OPS9_IMU_COMMAND_GAP_MS;
        }
        tx_status = READY;
    }
    if ((now - deadline) >= 0x80000000U) return;
    if (phase == FINISH)
    {
        cal_end();
        return;
    }
    tx_status = SENDING;
    Serial_tx_start(SENSOR, writes[phase], sizeof(writes[phase]));
}

void IMU_init(void)
{
    imu_para = (IMU_para_t){0};
    imu_para.age_ms = UINT16_MAX;
    angle_received = imu_frame_length = 0U;
    gyro_serial = 0U;
    tx_status = READY;
    reset_drift();
}

const IMU_para_t *IMU_tick(uint32_t now, uint8_t quiet)
{
    uint8_t data[OPS9_IMU_DMA_SIZE];
    int i, n;
    uint32_t age;
    Serial_tx_watchdog(SENSOR, now);
    wheels_quiet = quiet;
    imu_para.fresh = 0U;
    n = Serial_take(SENSOR, data);
    if (n < 0)
    {
        imu_frame_length = 0U;
        gyro_quiet = gyro_bins_used = 0U;
        clear_pp();
        leave_zupt();
    }
    if (imu_para.busy)
    {
        cal_service(now);
        return &imu_para;
    }
    if (!wheels_quiet) leave_zupt();
    for (i = 0; i < n; ++i) IMU_receive_byte(data[i], now);
    age = now - imu_para.last_update_tick;
    if (now - imu_para.gyro_tick > OPS9_ODOM_MAX_YAW_GAP_MS || age > 250U)
        leave_zupt();
    if (now - imu_para.gyro_tick > OPS9_IMU_TIMEOUT_MS) imu_para.rate_available = 0U;
    if (!wheels_quiet || !imu_para.rate_available ||
        now - imu_para.gyro_tick > OPS9_ODOM_MAX_YAW_GAP_MS) clear_pp();
    else if (pp_candidate && now - pp_since >= OPS9_ZUPT_ENTER_MS) imu_para.still_pp = 1U;
    if (age > OPS9_IMU_TIMEOUT_MS) angle_received = 0U;
    /* Latch saturation so a disconnected sensor cannot become fresh on
     * 32-bit tick rollover. A new angle is the only way out of saturation. */
    if (imu_para.fresh || imu_para.age_ms != UINT16_MAX)
        imu_para.age_ms = (uint16_t)(age > UINT16_MAX ? UINT16_MAX : age);
    imu_para.frame_valid = (uint8_t)(angle_received && n >= 0);
    imu_para.gyro_valid = (uint8_t)(imu_para.rate_available && n >= 0);
    return &imu_para;
}
