#include "chassis/chassis_control.h"

#include "arm/arm_control.h"
#include "chassis/chassis_kinematics.h"
#include "chassis/wheel_pid.h"
#include "cmsis_os.h"
#include "config/config_app.h"
#include "FreeRTOS.h"
#include "motor_bus/motor_bus_chassis.h"
#include "ops/ops_link.h"
#include "rk/rk_link.h"
#include "rk/rk_protocol.h"
#include "safety/safety_monitor.h"
#include "system/system_timing.h"
#include "task.h"

#include <math.h>
#include <string.h>
#include "chassis_traction.h"

static const uint8_t motor_addresses[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_MOTOR_ADDR_0, CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2, CHASSIS_MOTOR_ADDR_3
};
static const int8_t feedback_sign[CHASSIS_MOTOR_COUNT] = {
    CHASSIS_FEEDBACK_SIGN_0, CHASSIS_FEEDBACK_SIGN_1,
    CHASSIS_FEEDBACK_SIGN_2, CHASSIS_FEEDBACK_SIGN_3
};

static wheel_pid_t wheel_pid[CHASSIS_MOTOR_COUNT];
static int16_t target_rpm_x10[CHASSIS_MOTOR_COUNT];
static int16_t command_rpm_x10[CHASSIS_MOTOR_COUNT];
static float correction_rpm[CHASSIS_MOTOR_COUNT];
static int16_t prior_target_x10[CHASSIS_MOTOR_COUNT];
static uint32_t feedback_stamp[CHASSIS_MOTOR_COUNT];
/* X42S reports one wheel per query. Reference the target at the sample
 * time, then apply corrections to the current feed-forward as one group. */
#define TARGET_HISTORY (CHASSIS_PID_FEEDBACK_FRESH_MS/CHASSIS_TASK_PERIOD_MS+3U)
typedef struct {
    uint32_t ms;
    int16_t target[CHASSIS_MOTOR_COUNT];
} target_sample_t;
static target_sample_t history[TARGET_HISTORY];
static unsigned history_head, history_count;
/* Enabled RK station commands only. Never share slope state with OPS,
 * wheel debug or another lease. Units per 20 ms release, before mixing. */
typedef struct {
    float value, step;
} station_axis_t;
static struct {
    station_axis_t forward, left, turn;
    uint32_t generation;
    uint8_t active,yaw_override;
} station;

static void station_reset(void)
{
    if (!station.active) return;
    history_count=0U;
    memset(&station,0,sizeof(station));
}

static float station_shape(station_axis_t *s, float request)
{
    if (request == 0.f || request*s->value < 0.f) {
        memset(s,0,sizeof(*s));
        return 0.f;
    }
    const uint8_t spin=s==&station.turn;
    const float prev=fabsf(s->value);
    const float mag=fabsf(request), delta=mag-prev;
    /* Remaining speed required to unwind a step b is b*(b+j)/(2*j).
     * Taper before reaching the setpoint. j is change in step per tick. */
    /* The 50 ms RK point loop increments forward speed by 15 mm/s.
     * Preserve that ramp, but soften larger jumps. Strafe has a higher
     * mechanical gain and uses a smaller change per release. */
    const float j=spin ? 1.8f+fminf(3.f,.025f*prev) :
                        s==&station.forward ? 15.f : 6.f;
    const float limit=spin ? 8.f : 24.f;
    const float desired=copysignf(sqrtf(2.f*j*fabsf(delta)+.25f*j*j)-.5f*j,delta);
    const float step=wheel_pid_clamp(desired,limit);
    float next=prev+s->step+wheel_pid_clamp(step-s->step,j);
    if (delta>=0.f)
        next=fmaxf(prev,fminf(mag,next));
    else {
        /* A new, smaller nonzero request immediately reduces speed.
         * Limit rounding of that edge to 1 mm/s or .5 deg/s at most.
         * A brake may override the comfort bounds, never the reverse. */
        float room=fminf(.075f*mag,spin ? .5f : 1.f);
        next=fminf(prev,fmaxf(mag,fminf(next,mag+room)));
    }
    s->step=next-prev;
    s->value=copysignf(next,request);
    return s->value;
}
static float segment_mix;
static uint8_t slide_request, slide_active, slide_bad_mask;
static int16_t slide_limit_x10;
static uint8_t status_flags[CHASSIS_MOTOR_COUNT];

static volatile uint8_t stop_posted;
static volatile uint8_t emergency_posted;
static volatile uint8_t reinit_posted;
static volatile uint8_t debug_kind;
static volatile uint8_t debug_wheel;
static volatile int16_t debug_rpm;
static uint32_t debug_deadline_ms;

static uint8_t motor_ready_last;
static uint8_t safe_stopped;
static uint8_t motion_fault;
static volatile uint8_t motion_fault_source;
static volatile uint8_t motion_fault_wheel;
static volatile uint8_t motion_fault_flags;
static volatile uint8_t status_seen_mask;
static volatile uint8_t status_disabled_mask;
static volatile uint8_t status_special_mask;

static rk_chassis_status_t chassis_status;
static volatile uint16_t loop_period_last_ms;
static volatile uint16_t loop_period_max_ms;
static volatile uint32_t loop_max_us;
static volatile uint32_t loop_missed_releases;

static uint8_t all_zero(const int16_t values[CHASSIS_MOTOR_COUNT])
{
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        if (values[i] != 0) return 0U;
    }
    return 1U;
}

static void set_motion_fault(uint8_t source, uint8_t wheel, uint8_t flags)
{
    if (!motion_fault) {
        motion_fault_source = source;
        motion_fault_wheel = wheel;
        motion_fault_flags = flags;
    }
    motion_fault = 1U;
}

static void stop_all(void)
{
    station_reset();
    history_count=0U;
    slide_request=slide_active=slide_bad_mask=0U;
    segment_mix=0.f;
    memset(target_rpm_x10, 0, sizeof(target_rpm_x10));
    memset(command_rpm_x10, 0, sizeof(command_rpm_x10));
    memset(correction_rpm, 0, sizeof(correction_rpm));
    memset(prior_target_x10,0,sizeof(prior_target_x10));
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
        wheel_pid_reset(&wheel_pid[i]);
    motor_bus_chassis_stop();
    tc_clear();
}

static void set_velocity_with_gains(const chassis_gains_t *g, float vx, float vy, float yaw_deg_s)
{
    int16_t raw[CHASSIS_MOTOR_COUNT] = {0};
    if (!chassis_x_wheel_speed(g, vx, vy, yaw_deg_s, raw)) {
        stop_all();
        return;
    }

    tc_apply_slip(raw);
    (void)tc_group_step(target_rpm_x10,raw,CHASSIS_WHEEL_COMMAND_STEP_X10,1U);
}

static void set_body_velocity(float vx, float vy, float yaw_deg_s)
{
    set_velocity_with_gains(&chassis_gains,vx,vy,yaw_deg_s);
}

/* No new query. The task passes the same snapshot used by the route servo.
 * A zero or a revoked lease goes straight to the original stop path. */
static void tc_external_input(const rk_velocity_command_t *v,const ops_pose_t *pose,uint32_t now)
{
    if (!v->enabled || v->emergency_stop ||
        (!v->vx_mm_s && !v->vy_mm_s && !v->yaw_mdeg_s) ||
        (station.active && station.generation!=v->stream_generation)) return;
    uint8_t direction=(uint8_t)((v->vx_mm_s>0 ? 1 : v->vx_mm_s<0 ? 2 : 0) |
                                (v->vy_mm_s>0 ? 4 : v->vy_mm_s<0 ? 8 : 0));
    if (traction.seen && direction!=traction.direction) {
        tc_clear();
        return;
    }
    tc_observe(pose,now,TC_EXTERNAL,v->stream_generation,pose->raw_x_mm,
               pose->raw_y_mm,pose->yaw_deg);
    if (traction.seen) traction.direction=direction;
}

static void set_external_velocity(const rk_velocity_command_t *v)
{
    float x=(float)v->vx_mm_s, y=(float)v->vy_mm_s;
    float w=(float)v->yaw_mdeg_s*.001f;
    if (!v->enabled || v->emergency_stop || (!x && !y && !w)) {
        stop_all();
        return;
    }
    if (station.active && station.generation!=v->stream_generation) {
        stop_all();
        return;
    }
    if (fabsf(x)+fabsf(y)<=120.f &&
        ((!x && !y) || fabsf(w)<=35.f) &&
        (station.active || all_zero(target_rpm_x10))) {
        if (!station.active) history_count=0U;
        station.active=1U;
        station.generation=v->stream_generation;
        x=station_shape(&station.forward,x);
        y=station_shape(&station.left,y);
        w=station_shape(&station.turn,w);
        if (!x && !y && !w) {
            stop_all(); /* full reversal also retires the prior wheel ramp */
            return;
        }
        traction.launch=0U;
        /* A commanded turn can coast through a zero-yaw packet while
         * the outer loop finishes the move. Do not capture that angle. */
        if (v->yaw_mdeg_s) station.yaw_override=1U;
        if (station.yaw_override) tc_unlock();
        else w+=tc_hold(x,y,v->yaw_mdeg_s);
    } else {
        tc_unlock();
        station_reset();
        /* A high-speed external step has no station or OPS segment
         * jerk ramp. Establish rolling contact over 4-5 releases. */
        if (traction.seen && all_zero(target_rpm_x10)) traction.launch=1U;
        else if (traction.launch && traction.launch<5U) ++traction.launch;
    }
    set_body_velocity(x,y,w);
}

static uint8_t travel_request(float forward, float left, float yaw)
{
    return fabsf(forward)>=125.f && fabsf(left)<=40.f && fabsf(yaw)<=10.f;
}

static void set_segment_velocity(float vx, float vy, float yaw_deg_s, float fl, float fr)
{
    /* Start blending at 40 mm/s. The post-ramp sign test in
     * update_wheel_commands requires all four to drive in phase. The raw
     * kinematic differences (including yaw and slide) remain untouched. */
    segment_mix=fminf(1.f,fmaxf(0.f,(fabsf(vx)-40.f)/80.f));
    if (vx!=0.f || vy!=0.f || yaw_deg_s==0.f) {
        set_body_velocity(vx,vy,yaw_deg_s);
        return;
    }
    /* Pure spin only. Partial calibration of FL/FR/RR/RL wheel ratios from
     * signed centre drift during the 45 and 90 degree OPS measurements.
     * Opposite pairs sum to two, preserving the mean yaw scale. */
    static const float cw[4]={.978f,.930f,1.022f,1.070f};
    static const float ccw[4]={.982f,.970f,1.018f,1.030f};
    const float *ratio=yaw_deg_s<0.f ? cw : ccw;
    chassis_gains_t pivot=chassis_gains;
    const float correction[4]={fl,fr,-fl,-fr};
    for (unsigned i=0U;i<CHASSIS_MOTOR_COUNT;i++) pivot.wheel[i]*=ratio[i]+correction[i];
    set_velocity_with_gains(&pivot,0.f,0.f,yaw_deg_s);
}

static float sample_target(unsigned i, uint32_t stamp, float current)
{
    for (unsigned j=0;j<history_count;j++) {
        const target_sample_t *s=&history[(history_head+TARGET_HISTORY-1U-j)%TARGET_HISTORY];
        if ((uint32_t)(stamp-s->ms)<=CHASSIS_TASK_PERIOD_MS)
            return (float)s->target[i]*.1f;
    }
    return current;
}

static void set_route_velocity(const route_output_t *out)
{
    tc_unlock();
    station_reset();
    if (out->slide && !out->forward_mm_s && !out->left_mm_s && !out->yaw_deg_s) {
        /* Complete the stopped handoff as a group, including any target
         * left above one normal command step by the preceding pivot. */
        memset(target_rpm_x10,0,sizeof(target_rpm_x10));
    }
    if (!out->forward_mm_s && !out->left_mm_s && !out->yaw_deg_s) tc_clear();
    set_segment_velocity(out->forward_mm_s,out->left_mm_s,out->yaw_deg_s,
                         out->balance_fl,out->balance_fr);
    slide_request=out->slide && out->left_mm_s!=0.f;
    if (slide_request) {
        /* Round down at 0.1 RPM. Keep PID headroom inside the same
         * .0845/.095 m/s wire limits as the lateral scheduler. */
        const float wire=out->intermediate ? SLIDE_EXIT_MAX : SLIDE_WIRE_MAX;
        slide_limit_x10=(int16_t)(wire*SLIDE_NOMINAL/CHASSIS_WHEEL_MPS_PER_X10);
    }
}

/* Compare each encoder with its own timestamped target, including during
 * a staggered poll. Reject a spike before it reaches the D or I term.
 * This does not alter the raw RPM reported to the upper computer. */
static int slide_outlier(const wheel_pid_t *pid,float ref,float rpm,uint32_t stamp)
{
    if (fabsf(rpm-ref)>9.f+.20f*fabsf(ref)) return 1;
    float dt=.001f*(uint32_t)(stamp-pid->previous_ms);
    return pid->have_previous &&
           fabsf(rpm-pid->previous_measurement)>2.f+CHASSIS_WHEEL_RAMP_RPM_S*dt;
}

/* An encoder can still report an earlier target while the next wheel
 * group is being loaded. Reject only a speed outside this short envelope. */
static float station_deviation(unsigned i,uint32_t stamp,float reference,float rpm)
{
    float lo=reference,hi=reference;
    if (history_count<4U) { lo=fminf(lo,0.f); hi=fmaxf(hi,0.f); }
    for (unsigned j=0;j<history_count;j++) {
        const target_sample_t *v=&history[(history_head+TARGET_HISTORY-1U-j)%TARGET_HISTORY];
        if (stamp-v->ms<=60U) {
            float q=.1f*v->target[i];
            lo=fminf(lo,q);
            hi=fmaxf(hi,q);
        }
    }
    return fmaxf(0.f,fmaxf(rpm-hi,lo-rpm));
}

static void update_wheel_commands(uint32_t now, uint8_t feedback_allowed)
{
    static const int8_t drive_sign[CHASSIS_MOTOR_COUNT]={
        CHASSIS_DIR_SIGN_0,CHASSIS_DIR_SIGN_1,CHASSIS_DIR_SIGN_2,CHASSIS_DIR_SIGN_3
    };
    int8_t phase[CHASSIS_MOTOR_COUNT];
    const int8_t *sign=drive_sign;
    uint8_t slide=slide_request && feedback_allowed;
    slide_request=0U;
    if (slide!=slide_active) {
        /* Never carry a pivot sample into a slide or a lateral trim out. */
        history_count=0U;
        slide_bad_mask=0U;
        traction.isolated=0U;
        for (unsigned i=0;i<CHASSIS_MOTOR_COUNT;i++) {
            wheel_pid_reset(&wheel_pid[i]);
            correction_rpm[i]=0.f;
        }
        slide_active=slide;
    }
    float mix=segment_mix;
    segment_mix=0.f;
    if (slide) {
        for (unsigned i=0;i<CHASSIS_MOTOR_COUNT;i++)
            phase[i]=target_rpm_x10[i]<0 ? -1 : 1;
        sign=phase;
        mix=1.f;
    }
    int32_t first=target_rpm_x10[0]*sign[0];
    for (unsigned i=0;i<CHASSIS_MOTOR_COUNT;i++)
        if (first*target_rpm_x10[i]*sign[i]<=0) mix=0.f;
    const uint8_t external=traction.owner==TC_EXTERNAL && !station.active;
    if (!feedback_allowed || (mix<=0.f && !station.active && !external && !traction.active && traction.scale>=1.f)) {
        history_count=0U;
    } else {
        history[history_head].ms=now;
        memcpy(history[history_head].target,target_rpm_x10,sizeof(target_rpm_x10));
        history_head=(history_head+1U)%TARGET_HISTORY;
        if (history_count<TARGET_HISTORY) history_count++;
    }
    if (feedback_allowed) tc_remember(now,target_rpm_x10);
    uint8_t decelerating[CHASSIS_MOTOR_COUNT];
    int16_t group[CHASSIS_MOTOR_COUNT];
    const uint8_t reducing=traction.active || traction.scale<1.f;
    if (!reducing && !slide && !external && !station.active) traction.isolated=0U;
    float common=0.f;
    uint8_t complete=1U;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        int16_t prior=prior_target_x10[i], target=target_rpm_x10[i];
        prior_target_x10[i]=target;
        int braking=(int32_t)target*prior>0 && (int32_t)target*(prior-target)>0;
        decelerating[i]=(uint8_t)braking;
        int16_t actual_x10 = 0;
        uint32_t stamp = 0U;
        uint8_t fresh = feedback_allowed &&
            motor_bus_x42s_get_rpm(motor_addresses[i], &actual_x10, &stamp) &&
            (uint32_t)(now - stamp) <= CHASSIS_PID_FEEDBACK_FRESH_MS;

        /* Other wheels can still be driving during this wheel's zero
         * crossing. Retire its cached correction and the old sample. */
        if (!fresh || target_rpm_x10[i] == 0) {
            complete=0U;
            traction.isolated&=(uint8_t)~(1U<<i);
            if (fresh) feedback_stamp[i] = stamp;
            correction_rpm[i] = 0.0f;
            wheel_pid_reset(&wheel_pid[i]);
            continue;
        }

        if (feedback_sign[i] < 0) actual_x10 = (int16_t)-actual_x10;
        if (stamp != feedback_stamp[i]) {
            feedback_stamp[i] = stamp;
            float target_rpm = (float)target_rpm_x10[i] * 0.1f;
            if (station.active || external || reducing)
                target_rpm=sample_target(i,stamp,0.f);
            else if (mix>0.f)
                target_rpm+=mix*(sample_target(i,stamp,slide ? 0.f : target_rpm)-target_rpm);
            float measured_rpm = (float)actual_x10 * 0.1f;
            if (slide || station.active || external || reducing) {
                float excess=(station.active || external) ? station_deviation(i,stamp,target_rpm,measured_rpm) :
                               (measured_rpm-target_rpm)*copysignf(1.f,target_rpm);
                if ((station.active || external) ? excess>9.f+.20f*fabsf(target_rpm) :
                    (target_rpm*target<=0.f ||
                     slide_outlier(&wheel_pid[i],target_rpm,measured_rpm,stamp))) {
                    if (slide) slide_bad_mask|=(uint8_t)(1U<<i);
                    traction.isolated|=(uint8_t)(1U<<i);
                    correction_rpm[i]=0.f;
                    wheel_pid_reset(&wheel_pid[i]);
                    continue;
                }
                if (slide) slide_bad_mask&=(uint8_t)~(1U<<i);
                /* Quarantine sustained overspeed even below the hard
                 * spike gate. Do not copy this wheel's error into a peer. */
                if (excess>3.f+.20f*fabsf(target_rpm)) {
                    traction.isolated|=(uint8_t)(1U<<i);
                    correction_rpm[i]=0.f;
                    wheel_pid[i].integral*=.70f;
                    if (braking && wheel_pid[i].integral*target>0.f) wheel_pid[i].integral=0.f;
                    wheel_pid[i].have_previous=0U;
                    continue;
                }
                traction.isolated&=(uint8_t)~(1U<<i);
            }
            tc_wheel_sample(i,actual_x10,stamp);
            const float previous_i=wheel_pid[i].integral;
            float command_rpm = wheel_pid_update(
                &wheel_pid[i], target_rpm, measured_rpm, stamp
            );
            if (reducing) {
                command_rpm+=.75f*previous_i-wheel_pid[i].integral;
                wheel_pid[i].integral=.75f*previous_i;
            }
            correction_rpm[i] = command_rpm - target_rpm;
        }
        /* Also handle a repeated sample: a cached acceleration trim must
         * not keep pushing after the feed-forward target has fallen. */
        if (braking) {
            if (wheel_pid[i].integral*target>0.f) wheel_pid[i].integral=0.f;
            if (correction_rpm[i]*target>0.f) correction_rpm[i]=0.f;
        }
        common+=correction_rpm[i]*sign[i];
    }
    /* Suppress differential PID kicks from staggered ages during acceleration.
     * Keep 25% independent trim for persistent load differences. Never
     * import a missing wheel's residual into another wheel. */
    common/=(float)CHASSIS_MOTOR_COUNT;
    /* Different sample instants cannot identify a simultaneous yaw or
     * scrub error. Use only the in-phase component of a staggered slide
     * group. Fade out the entire correction together below 8 RPM. */
    const uint8_t staggered=slide && complete &&
        (feedback_stamp[0]!=feedback_stamp[1] || feedback_stamp[0]!=feedback_stamp[2] ||
         feedback_stamp[0]!=feedback_stamp[3]);
    if (staggered) {
        float slowest=(float)CHASSIS_WHEEL_LIMIT_RPM;
        for (unsigned i=0U;i<CHASSIS_MOTOR_COUNT;i++)
            slowest=fminf(slowest,.1f*fabsf((float)target_rpm_x10[i]));
        common*=fminf(1.f,fmaxf(0.f,(slowest-5.f)/3.f));
    }
    for (unsigned i=0U;i<CHASSIS_MOTOR_COUNT;i++) {
        float trim=correction_rpm[i];
        if (complete && !traction.isolated && !reducing) {
            if (staggered)
                trim=sign[i]*common;
            else trim+=mix*.75f*(sign[i]*common-trim);
        }
        /* The inner drive brakes to zero. A delayed outer-loop correction
         * must never reverse a wheel, even on a repeated feedback stamp. */
        float feed=(float)target_rpm_x10[i]*.1f;
        if (station.active)
            trim=wheel_pid_clamp(trim,fminf(1.f,.08f*fabsf(feed)));
        if (external)
            trim=complete && !traction.isolated ? wheel_pid_clamp(trim,fminf(1.f,.05f*fabsf(feed))) : 0.f;
        if (reducing) trim=feed*trim>=0.f ? 0.f : wheel_pid_clamp(trim,fminf(.55f,.05f*fabsf(feed)));
        if (traction.isolated&(uint8_t)(1U<<i)) trim=0.f;
        if (slide) {
            /* With an incomplete group use feed-forward alone. Limit the
             * residual on each wheel, especially near zero crossings. */
            trim=!complete || slide_bad_mask || traction.isolated ? 0.f :
                 wheel_pid_clamp(trim,fminf(1.f,.08f*fabsf(feed)));
        }
        if (decelerating[i]) {
            /* Blending must not reintroduce a pushing trim. As the target
             * tends to zero the inner speed drive owns the last few rpm. */
            trim=feed*trim>0.f ? 0.f : wheel_pid_clamp(trim,.08f*fabsf(feed));
        }
        float requested = feed + trim;
        if (requested * (float)target_rpm_x10[i] < 0.0f)
            requested = 0.0f;
        requested = wheel_pid_clamp(requested, (float)CHASSIS_WHEEL_LIMIT_RPM);
        group[i]=(int16_t)lroundf(requested * 10.0f);
    }
    if (slide && !all_zero(group)) {
        const int16_t step=(int16_t)(SLIDE_WHEEL_ACCEL_MPS2*
            (.001f*CHASSIS_TASK_PERIOD_MS)/CHASSIS_WHEEL_MPS_PER_X10);
        tc_wire_limit(group,slide_limit_x10);
        (void)tc_group_step(command_rpm_x10,group,step,0U);
        tc_wire_limit(command_rpm_x10,slide_limit_x10);
    } else {
        if (station.active && traction.hold && station.left.value!=0.f)
            tc_wire_limit(group,(int16_t)(SLIDE_WIRE_MAX*SLIDE_NOMINAL/CHASSIS_WHEEL_MPS_PER_X10));
        memcpy(command_rpm_x10,group,sizeof(group));
    }
}

/* Never retain old motion. At a live gate, if feedback cancelled all
 * four outputs, use the current ramp-limited request. */
static void preserve_gate_request(uint8_t rolling)
{
    if (rolling && !slide_active && all_zero(command_rpm_x10))
        memcpy(command_rpm_x10,target_rpm_x10,sizeof(command_rpm_x10));
}

static void monitor_drive_status(uint32_t now)
{
    static uint32_t next_request_ms;
    static uint8_t request_index;

    if ((int32_t)(now - next_request_ms) >= 0) {
        (void)motor_bus_x42s_request_status(motor_addresses[request_index]);
        request_index = (uint8_t)((request_index + 1U) % CHASSIS_MOTOR_COUNT);
        next_request_ms = now + CHASSIS_STATUS_POLL_MS;
    }

    uint8_t seen = 0U, disabled = 0U, special = 0U;
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        uint8_t flags = 0U;
        uint32_t age = 0U;
        if (!motor_bus_x42s_get_status_flags(motor_addresses[i], &flags, &age) ||
            age > CHASSIS_PID_FEEDBACK_FRESH_MS)
            continue;

        status_flags[i] = flags;
        seen |= (uint8_t)(1U << i);
        if (!(flags & 0x01U)) disabled |= (uint8_t)(1U << i);
        if (flags & 0x0CU) special |= (uint8_t)(1U << i);
    }
    status_seen_mask = seen;
    status_disabled_mask = disabled;
    status_special_mask = special;
}

void chassis_request_wheel_debug(uint8_t wheel, int16_t rpm)
{
    if (rpm != 0 && (!motor_bus_chassis_ready() || !motor_bus_chassis_stopped()))
        return;
    if (rpm == 0) {
        chassis_post_stop(0U);
        return;
    }
    debug_wheel = wheel;
    debug_rpm = rpm;
    debug_kind = wheel < CHASSIS_MOTOR_COUNT ? 1U : 0U;
}

void chassis_request_all_wheels_debug(int16_t rpm)
{
    if (rpm != 0 && (!motor_bus_chassis_ready() || !motor_bus_chassis_stopped()))
        return;
    if (rpm == 0) {
        chassis_post_stop(0U);
        return;
    }
    debug_rpm = rpm;
    debug_kind = 2U;
}

void chassis_request_motor_reinit(void)
{
    reinit_posted = 1U;
    chassis_post_stop(0U);
}

uint8_t chassis_request_service_reset(void)
{
    if (!motor_bus_chassis_stopped() || safety_is_estop() || arm_is_busy())
        return 0U;
    ops_link_request_reset();
    chassis_request_motor_reinit();
    return 1U;
}

void chassis_post_stop(uint8_t emergency)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    stop_posted = 1U;
    emergency_posted |= emergency;
    __set_PRIMASK(irq);
    motor_bus_chassis_stop();
}

void chassis_init(void)
{
    tc_clear();
    station_reset();
    history_count=history_head=0U;
    slide_request=slide_active=slide_bad_mask=0U;
    segment_mix=0.f;
    motor_bus_chassis_init();
    for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
        wheel_pid_init(&wheel_pid[i], CHASSIS_PID_KP, CHASSIS_PID_KI, CHASSIS_PID_KD,
                       CHASSIS_PID_INTEGRAL_LIMIT_RPM,
                       CHASSIS_PID_CORRECTION_LIMIT_RPM);
    }
    memset(target_rpm_x10, 0, sizeof(target_rpm_x10));
    memset(command_rpm_x10, 0, sizeof(command_rpm_x10));
    memset(correction_rpm, 0, sizeof(correction_rpm));
    memset(prior_target_x10,0,sizeof(prior_target_x10));
    memset(feedback_stamp, 0, sizeof(feedback_stamp));
    stop_posted = 0U;
    emergency_posted = 0U;
    reinit_posted = 0U;
    debug_kind = 0U;
    motor_ready_last = 0U;
    safe_stopped = 0U;
    motion_fault = 0U;
    motion_fault_source = CHASSIS_FAULT_NONE;
    motion_fault_wheel = 0xFFU;
    motion_fault_flags = 0U;
    memset(&chassis_status, 0, sizeof(chassis_status));
    rk_link_set_chassis_motion_allowed(0U);
}

uint8_t chassis_is_safe_stopped(void)
{
    return safe_stopped;
}

void chassis_read_status(rk_chassis_status_t *status)
{
    if (status == NULL) return;
    taskENTER_CRITICAL();
    *status = chassis_status;
    taskEXIT_CRITICAL();
}

uint16_t chassis_get_loop_period_max_ms(void)
{
    return loop_period_max_ms;
}

uint16_t chassis_get_loop_period_last_ms(void)
{
    return loop_period_last_ms;
}

void chassis_read_timing(uint32_t *max_us, uint32_t *misses)
{
    if (max_us != NULL) *max_us = loop_max_us;
    if (misses != NULL) *misses = loop_missed_releases;
}

void chassis_get_motor_fault_diag(uint8_t *source, uint8_t *wheel, uint8_t *flags,
                                  uint8_t statuses[4], uint8_t *seen_mask,
                                  uint8_t *disabled_mask, uint8_t *special_mask)
{
    if (source != NULL) *source = motion_fault_source;
    if (wheel != NULL) *wheel = motion_fault_wheel;
    if (flags != NULL) *flags = motion_fault_flags;
    if (statuses != NULL) memcpy(statuses, status_flags, sizeof(status_flags));
    if (seen_mask != NULL) *seen_mask = status_seen_mask;
    if (disabled_mask != NULL) *disabled_mask = status_disabled_mask;
    if (special_mask != NULL) *special_mask = status_special_mask;
}

void chassis_task(void *argument)
{
    (void)argument;
    uint32_t next_tick = osKernelGetTickCount();

    for (;;) {
        uint32_t now = HAL_GetTick();
#ifdef DWT
        uint32_t cycles = DWT->CYCCNT;
#endif
        uint8_t stop_event, emergency_event;
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        stop_event = stop_posted;
        emergency_event = emergency_posted;
        stop_posted = 0U;
        emergency_posted = 0U;
        if (reinit_posted) {
            motor_bus_chassis_request_reinit();
            reinit_posted = 0U;
        }
        __set_PRIMASK(irq);

        safety_beat(SAFETY_BEAT_CHASSIS);
        uint8_t ready = motor_bus_chassis_ready();
        if (ready != motor_ready_last) {
            rk_link_set_chassis_motion_allowed(ready);
            motor_ready_last = ready;
        }
        uint8_t module_fault = motor_bus_chassis_fault();
        if (ready && !module_fault && motion_fault) {
            motion_fault = 0U;
            motion_fault_source = CHASSIS_FAULT_NONE;
            motion_fault_wheel = 0xFFU;
            motion_fault_flags = 0U;
        } else if (module_fault) {
            set_motion_fault(CHASSIS_FAULT_MOTION_JOB, 0xFFU, 0U);
        } else if (motion_fault) {
            motor_bus_chassis_stop();
        }

        uint8_t allowed=ready && !module_fault && !motion_fault && !safety_is_estop() &&
                        !stop_event && !emergency_event;
        uint8_t stationary=motor_bus_chassis_stopped() && all_zero(target_rpm_x10);
        rk_link_service_segments(stationary,allowed && !debug_kind);
        ops_pose_t pose;
        ops_link_get_pose(&pose, now);
        route_output_t route_output;
        uint8_t segment_owned=segment_route_busy();
        segment_route_wheel_mismatch(slide_bad_mask);
        segment_route_tick(&pose,HAL_GetTick(),allowed && rk_link_segments_current(),
                           stationary,&route_output);
        if (!segment_route_busy()) rk_link_set_nav_active(0U);

        uint8_t moving = 0U;
        uint8_t link_alive = 0U;
        if (allowed) {
            rk_velocity_command_t velocity = {0};
            uint8_t command_valid = rk_link_get_command(&velocity, now);
            link_alive = command_valid;
            if (segment_owned) {
                /* The route computes a successor in this same tick. Keep
                 * wheel ramp/PID history across joins; cancellation wins. */
                if (segment_route_busy() && rk_link_segments_current() && !stop_posted && !emergency_posted) {
                    link_alive=1U;
                    if (route_output.forward_mm_s || route_output.left_mm_s || route_output.yaw_deg_s) {
                        route_report_t current;
                        segment_route_snapshot(&current);
                        tc_observe(&pose,HAL_GetTick(),TC_ROUTE,current.token,
                                   current.pose.x*1000.f,current.pose.y*1000.f,current.pose.yaw/TC_RAD_PER_DEG);
                    }
                    set_route_velocity(&route_output);
                    moving=!all_zero(target_rpm_x10);
                } else {
                    stop_all();
                }
            } else if (debug_kind != 0U) {
                tc_clear();
                station_reset();
                if (motor_bus_chassis_stopped()) debug_deadline_ms = now + CHASSIS_DEBUG_IDLE_MS;
                if ((int32_t)(now - debug_deadline_ms) >= 0) {
                    debug_kind = 0U;
                    stop_all();
                } else {
                    memset(target_rpm_x10, 0, sizeof(target_rpm_x10));
                    if (debug_kind == 2U) {
                        for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
                            target_rpm_x10[i] = (int16_t)(debug_rpm * 10);
                    } else if (debug_wheel < CHASSIS_MOTOR_COUNT) {
                        target_rpm_x10[debug_wheel] = (int16_t)(debug_rpm * 10);
                    }
                    moving = !all_zero(target_rpm_x10);
                }
            } else if (command_valid) {
                tc_external_input(&velocity,&pose,HAL_GetTick());
                set_external_velocity(&velocity);
                moving = !all_zero(target_rpm_x10);
            } else {
                stop_all();
            }

            update_wheel_commands(now, moving);
            preserve_gate_request(segment_owned && route_output.intermediate && moving);
            if (moving && (!segment_owned || rk_link_segments_current()) &&
                !stop_posted && !emergency_posted && !safety_is_estop()) {
                if (segment_owned && travel_request(route_output.forward_mm_s,route_output.left_mm_s,
                                                      route_output.yaw_deg_s))
                    motor_bus_chassis_set_travel(command_rpm_x10);
                else
                    motor_bus_chassis_set_velocity(command_rpm_x10);
            } else {
                motor_bus_chassis_stop();
            }
        } else {
            debug_kind = 0U;
            stop_all();
        }
        safe_stopped = motor_bus_chassis_stopped();
        monitor_drive_status(now);

        int16_t actual_rpm_x10[CHASSIS_MOTOR_COUNT] = {0};
        int16_t sent_rpm_x10[CHASSIS_MOTOR_COUNT];
        motor_bus_chassis_sent(sent_rpm_x10);
        uint16_t actual_mask = 0U;
        motor_bus_x42s_get_actual_rpm_x10(actual_rpm_x10, &actual_mask);
        for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i) {
            if (feedback_sign[i] < 0) actual_rpm_x10[i] = (int16_t)-actual_rpm_x10[i];
        }

        rk_chassis_status_t status = {0};
        segment_route_snapshot(&status.segments);
        /* Repeat the terminal report for one second, then resume legacy
         * idle telemetry without retaining stale arrival/fault flags. */
        if (status.segments.state>=NAV_DONE && HAL_GetTick()-status.segments.tick>1000U)
            status.segments=(route_report_t){0};
        if (status.segments.state==NAV_RUNNING) status.flags |= RK_STATUS_FLAG_NAV_ACTIVE;
        if (status.segments.state==NAV_DONE) status.flags |= RK_STATUS_FLAG_NAV_ARRIVED;
        if (status.segments.state==NAV_ERROR) status.flags |= RK_STATUS_FLAG_NAV_FAULT;
        status.nav_state=status.segments.state;
        status.uptime_ms = now;
        status.x_mm = (int32_t)(pose.valid ? pose.x_mm : 0.0f);
        status.y_mm = (int32_t)(pose.valid ? pose.y_mm : 0.0f);
        status.yaw_mdeg = (int32_t)((pose.valid ? pose.yaw_deg : 0.0f) * 1000.0f);
        status.ops_flags = (pose.valid ? 1U : 0U) | (pose.ready ? 2U : 0U);
        status.actual_valid_mask = actual_mask;
        memcpy(status.actual_rpm_x10, actual_rpm_x10, sizeof(actual_rpm_x10));
        for (unsigned i = 0U; i < CHASSIS_MOTOR_COUNT; ++i)
            status.wheel_rpm[i] = (int16_t)lroundf((float)sent_rpm_x10[i] * 0.1f);
        if (ready) status.flags |= RK_STATUS_FLAG_MOTOR_READY;
        if (safe_stopped) status.flags |= RK_STATUS_FLAG_SAFE_STOPPED;
        if (pose.valid) status.flags |= RK_STATUS_FLAG_OPS_VALID;
        if (link_alive) status.flags |= RK_STATUS_FLAG_LINK_ALIVE;
        if (moving) status.flags |= RK_STATUS_FLAG_ENABLED;
        if (emergency_event || safety_is_estop()) status.flags |= RK_STATUS_FLAG_EMERGENCY_STOP;
        status.safety_flags = safety_get_flags() |
            ((motion_fault || module_fault) ? SAFETY_FLAG_MOTOR_FAULT : 0U);
        taskENTER_CRITICAL();
        chassis_status = status;
        taskEXIT_CRITICAL();

#ifdef DWT
        uint32_t elapsed_us = (DWT->CYCCNT - cycles) / (SystemCoreClock / 1000000U);
        if (elapsed_us > loop_max_us) loop_max_us = elapsed_us;
#endif
        static uint32_t last_loop_ms;
        uint16_t period = last_loop_ms == 0U ? 0U : (uint16_t)(now - last_loop_ms);
        last_loop_ms = now;
        loop_period_last_ms = period;
        if (period > loop_period_max_ms) loop_period_max_ms = period;
        loop_missed_releases += system_wait_period(&next_tick, CHASSIS_TASK_PERIOD_MS);
    }
}
