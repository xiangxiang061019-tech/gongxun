#include "arm_internal.h"

#define FD_DWELL_GAP_MS    45U /* a missed sample is not evidence of stillness */
#define FD_DWELL_MS        35U
#define R_DWELL_MS         50U
#define PROFILE_LIMIT_TOL 1.5f /* linear feedback only, never a command allowance */

arm_profile_t profiles[3];
axis_stream_t axis_stream[3];
/* Direction is a property of witnessed encoder travel. A queued
 * setpoint, a failed transmission or jitter inside 0.05 is not motion. */
int8_t last_dir[3];
static struct {
    int32_t command,trim,raw;
    uint8_t valid;
} held[3];

void arm_reset_direction(uint8_t axis)
{
    last_dir[axis]=0;
    held[axis].valid=0;
    g[axis].trim_c=0;
}

static void witness(uint8_t axis,int32_t raw)
{
    if(axis==ARM_AXIS_Z) return;
    arm_profile_t *p=&profiles[axis];
    if(!p->marked) { p->mark_raw=raw; p->marked=1; return; }
    int64_t delta=((int64_t)raw-p->mark_raw)*g_cfg[axis].dir_sign*
                  (int32_t)roundf(g_mpr[axis]*100.f);
    /* Require >= 0.25 deg / 0.25 mm real travel so 2-count R settling
     * overshoot (0.067 deg) never flips the tracked flank direction. */
    if(delta>25*3600 || delta< -25*3600) {
        last_dir[axis]=(int8_t)(delta>0 ? 1:-1);
        p->mark_raw=raw;
        held[axis].valid=0;
    }
}

/* Quantize the increment independently of the nominal count. In
 * particular, 0.35 deg is 10.5 counts: +/-11 on either side of zero. */
static int32_t take_up_ticks(uint8_t axis,int32_t command,int32_t trim)
{
    const int32_t pitch=(int32_t)roundf(g_mpr[axis]*100.f);
    int32_t extra=(trim*3600+(trim>=0 ? pitch/2 : -pitch/2))/pitch;
    return arm_mm_to_tenths(axis,command/100.f)+extra*g_cfg[axis].dir_sign;
}

/* The logical endpoint, the planned endpoint and the actual FD count
 * must all fit the travel envelope. Rounding command and trim separately
 * can put 4.85 + 0.15 mm at count 451, outside the 450-count limit. */
uint8_t arm_x_travel_goal(int32_t command,int32_t physical)
{
    if(command<0 || physical<0 || command>500 || physical>500) return 0;
    int32_t pitch=(int32_t)roundf(g_mpr[ARM_AXIS_X]*100.f);
    int64_t n=(int64_t)take_up_ticks(ARM_AXIS_X,command,physical-command)*g_cfg[ARM_AXIS_X].dir_sign;
    return n>=0 && n*pitch<=500LL*3600;
}

static int8_t logical_flank(uint8_t axis,int32_t command,int32_t raw,int32_t amount)
{
    const arm_axis_cfg_t *cfg=&g_cfg[axis];
    const int32_t pitch=(int32_t)roundf(g_mpr[axis]*100.f);
    const int64_t here=((int64_t)raw-g[axis].zero_raw)*cfg->dir_sign*pitch;
    int32_t logical_here;
    if(held[axis].valid) {
        int64_t drift=((int64_t)raw-held[axis].raw)*pitch;
        if(drift<=15*3600 && drift>=-15*3600) logical_here=held[axis].command;
        else logical_here=(int32_t)((here+(here>=0?1800:-1800))/3600)-last_dir[axis]*amount;
    } else {
        logical_here=(int32_t)((here+(here>=0?1800:-1800))/3600)-last_dir[axis]*amount;
    }
    int32_t lmove=command-logical_here;
    if(lmove>5) return 1;
    if(lmove<-5) return -1;
    return last_dir[axis];
}

uint8_t arm_physical_goal(uint8_t axis,int32_t command,int32_t raw,int32_t *offset)
{
    const arm_axis_cfg_t *cfg=&g_cfg[axis];
    const int32_t lo=(int32_t)roundf(cfg->min_mm*100.f);
    const int32_t hi=(int32_t)roundf(g_max_mm[axis]*100.f);
    *offset=0;
    if(command<lo || command>hi) return 0;
    if(axis==ARM_AXIS_Z) return 1;
    const int32_t pitch=(int32_t)roundf(g_mpr[axis]*100.f);
    const int32_t amount=(int32_t)roundf(100.f*(axis==ARM_AXIS_R ? g_r_backlash_deg:g_x_backlash_mm));
    if(!amount) return 1;
    /* Persistent signed flank bias: keeps tooth engagement across consecutive
     * same-direction moves and small nudges, and clamps cleanly at soft limits. */
    int8_t flank=logical_flank(axis,command,raw,amount);
    if(!flank) return 1;
    int32_t eff_hi=hi;
    if(axis==ARM_AXIS_X && command<=500 && eff_hi>500) eff_hi=500;
    int32_t physical=command+flank*amount;
    if(physical<lo) physical=lo;
    if(physical>eff_hi) physical=eff_hi;
    int32_t trim=physical-command;
    int32_t ticks=take_up_ticks(axis,command,trim);
    while(trim && ((int64_t)ticks*cfg->dir_sign*pitch<(int64_t)lo*3600 ||
                   (int64_t)ticks*cfg->dir_sign*pitch>(int64_t)eff_hi*3600)) {
        trim+=(trim>0 ? -1 : 1);
        ticks=take_up_ticks(axis,command,trim);
    }
    int64_t target=(int64_t)ticks+g[axis].zero_raw;
    if(target<INT32_MIN || target>INT32_MAX) return 0;
    *offset=trim;
    return 1;
}

uint8_t arm_preview_goal(uint8_t axis,int32_t command,int32_t *physical)
{
    int32_t trim,raw=g[axis].pos_tenths,cached;
    uint32_t age;
    if(axis!=ARM_AXIS_Z && motor_bus_x42s_get_position(g_cfg[axis].addr,&cached,&age) && age<=FD_FRESH_MS)
        raw=cached;
    if(!arm_physical_goal(axis,command,raw,&trim)) return 0;
    *physical=command+trim;
    return 1;
}

static void profile_release(uint8_t axis, uint8_t abort_move)
{
    if(abort_move && axis!=ARM_AXIS_Z) {
        uint32_t age;
        int32_t raw;
        if(profiles[axis].marked && motor_bus_x42s_get_position(g_cfg[axis].addr,&raw,&age) && age<=FD_FRESH_MS)
            witness(axis,raw);
        held[axis].valid=0;
    }
    memset(&axis_stream[axis],0,sizeof(axis_stream[axis]));
    if (profiles[axis].owned) (void)motor_bus_arm_end(g_cfg[axis].addr, abort_move);
    if (abort_move) leave_group(axis);
    memset(&profiles[axis], 0, sizeof(profiles[axis]));
}

void arm_issue_stop(uint8_t axis)
{
    {
        uint8_t owned = profiles[axis].owned;
        profile_release(axis, 1U);
        if (owned) return; /* reserved FE also works with a full control FIFO */
    }
    if (axis==ARM_AXIS_Z) motor_bus_z_hold();
    else (void)motor_bus_x42s_stop(g_cfg[axis].addr, 0U);
}

void profile_fault(uint8_t axis, uint8_t code)
{
    arm_axis_rt_t *r = &g[axis];
    arm_issue_stop(axis);
    r->move_issued = 0U;
    r->flags &= (uint8_t)~(ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
    r->fault = code;
    r->state = ARM_STATE_FAULT;
}

void profile_motor_fault(uint8_t axis, uint8_t detail)
{
    uint8_t mf = profiles[axis].mf;
    /* A failed begin/ready may precede this move's first feedback pair. */
    if (detail <= ARM_PROFILE_READY_ERR)
        (void)motor_bus_x42s_get_status_flags(g_cfg[axis].addr, &mf, NULL);
    g[axis].profile_fault_detail = detail;
    g[axis].profile_fault_mf = mf;
    profile_fault(axis, ARM_FAULT_MOTOR);
}

static int32_t profile_goal_ticks(uint8_t axis, float goal)
{
    /* Round on the actual encoder lattice, never toward the forbidden side
     * of a gate. With a 40 mm pitch, 85.06 mm is between two counts. */
    if(axis!=ARM_AXIS_Z && g[axis].trim_c)
        return take_up_ticks(axis,g[axis].command_c,g[axis].trim_c);
    const int32_t dir=g_cfg[axis].dir_sign;
    int32_t n=arm_mm_to_tenths(axis,goal)*dir;
    int32_t pitch=(int32_t)roundf(g_mpr[axis]*100.f);
    int32_t lo=(int32_t)roundf(g_cfg[axis].min_mm*100.f);
    int32_t hi=(int32_t)roundf(g_max_mm[axis]*100.f);
    if (axis==ARM_AXIS_Z) {
        float gate=lift.active ? lift.gate : g_r_safe_z_mm;
        if (lift.active && lift.arch_phase==ARCH_RISE) gate=lift.cmd.z_cruise_cmm*.01f;
        if (lift.active && lift.arch_phase==ARCH_GUARDED) gate=lift.guard_cmm/100.f;
        if (goal>=gate || (lift.active && lift.arch_phase==ARCH_RISE))
            lo=(int32_t)roundf(gate*100.f);
    }
    if (axis==ARM_AXIS_X && goal<=5.f && hi>500) hi=500;
    if ((int64_t)n*pitch<(int64_t)lo*3600) ++n;
    if ((int64_t)n*pitch>(int64_t)hi*3600) --n;
    return n*dir;
}

/* Absolute position mode takes over directly on the deceleration branch.
 * Do not issue zero velocity, wait for rest, or add a second trim move. */
static void profile_send(uint8_t axis,uint32_t now_ms,float d)
{
    arm_axis_rt_t *r=&g[axis];
    axis_stream_t *s=&axis_stream[axis];
    arm_profile_t *p=&profiles[axis];
    const float pitch=g_mpr[axis];
    const int64_t raw=(int64_t)r->zero_raw+profile_goal_ticks(axis,r->target_mm);
    if (raw<INT32_MIN || raw>INT32_MAX) { profile_fault(axis,ARM_FAULT_LIMIT); return; }
    float decel=s->curve.down_jerk ? 1700.f:s->a_max;
    float approach=sqrtf(2.f*decel*d);
    float v=fminf(s->v_max,fmaxf(pitch/600.f,approach));
    uint16_t min_rpm=(axis==ARM_AXIS_R) ? 45U : 25U;
    uint16_t rpm=(uint16_t)fmaxf((float)min_rpm,floorf(v*600.f/pitch));
    /* The braking envelope is a ceiling. With a stretched axis or a slightly
     * old encoder update it can exceed the actual last F6 setpoint. Keep FD
     * from accelerating the drive again on the final millimetres, while never
     * dropping below min_rpm (prevents 0.1 RPM crawl after slight overshoot). */
    if (p->last_stream_rpm_x10) {
        uint16_t cap_rpm=p->last_stream_rpm_x10>min_rpm ? p->last_stream_rpm_x10 : min_rpm;
        if (rpm>cap_rpm) rpm=cap_rpm;
    }
    v=rpm*pitch/600.f;
    uint16_t ramp=(uint16_t)fmaxf(1.f,roundf(decel*60.f/pitch));
    HAL_StatusTypeDef status=motor_bus_arm_lock(g_cfg[axis].addr,(int32_t)raw,rpm,ramp);
    if (status==HAL_BUSY) return;
    if (status!=HAL_OK) { profile_motor_fault(axis,ARM_PROFILE_LOCK_FAIL); return; }
    p->phase=FD_ACK;
    p->goal=r->target_mm;
    p->settle_ms=0U;
    p->relock_ms=now_ms;
    r->deadline_ms=now_ms+ARM_MOVE_TIMEOUT_MS+(uint32_t)ceilf(1000.f*d/v);
    r->move_issued=1U;
}

static uint8_t current_guard(uint8_t axis,uint32_t now_ms)
{
    axis_stream_t *s=&axis_stream[axis];
    if (axis!=ARM_AXIS_Z || !s->started) return 1U;
    uint16_t ma=0;
    uint32_t age;
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    uint8_t valid=motor_bus_arm_phase(ARM_Z_MOTOR_ADDR,&ma,&age);
    uint32_t stamp=valid ? HAL_GetTick()-age : 0U;
    __set_PRIMASK(key);
    if (valid && age<=110U) {
        /* Count distinct sensor frames only. Freeze the reference during
         * a suspected impact so the first peak cannot hide the second. */
        if (s->cruise_ma>0 && stamp!=s->phase_stamp) {
            if (stamp-s->phase_stamp>110U) s->over_current=0;
            if (ma>=ARM_Z_SEEK_CURRENT_MA && ma>=s->cruise_ma+ARM_Z_CRASH_DELTA_MA)
                ++s->over_current;
            else s->over_current=0;
        }
        if (ma>=ARM_Z_CRASH_CURRENT_MA || s->over_current>=2U) {
            profile_motor_fault(axis,ARM_PROFILE_CURRENT);
            return 0U;
        }
        if(!s->cruise_ma || stamp!=s->phase_stamp) {
            if(ma && !s->over_current)
                s->cruise_ma=s->cruise_ma>0.f ? .90f*s->cruise_ma+.10f*ma : (float)ma;
            s->phase_stamp=stamp;
        }
    } else if (now_ms-s->epoch>110U) {
        profile_motor_fault(axis,ARM_PROFILE_CURRENT);
        return 0U;
    }
    return 1U;
}

static void stream_command(uint8_t axis,uint32_t now_ms,uint32_t stamp,float remaining)
{
    axis_stream_t *s=&axis_stream[axis];
    arm_axis_rt_t *r=&g[axis];
    uint8_t addr=g_cfg[axis].addr;
    float elapsed=.001f*(float)(now_ms-s->epoch);
    /* A jam can be visible before the absolute following limit. Compare
     * independent encoder samples, never repeated reads from the cache. */
    if(axis==ARM_AXIS_Z && (!s->sampled || stamp!=s->stamp)) {
        float ref=arm_stream_at(s,.001f*(float)(int32_t)(stamp-s->epoch)).p;
        if(!s->sampled || fabsf(r->pos_mm-s->motion_pos)>.055f) {
            s->motion_stamp=stamp; s->motion_pos=r->pos_mm; s->motion_ref=ref;
        } else if(stamp-s->motion_stamp>=90 && fabsf(ref-s->motion_ref)>2.5f) {
            profile_motor_fault(axis,ARM_PROFILE_FOLLOW);
            return;
        }
    }
    arm_observe(s,r->pos_mm,stamp);
    float z_follow_limit=s->curve.dir>0.f ? 8.5f : 7.0f;
    if (axis==ARM_AXIS_Z && fabsf(s->error)>z_follow_limit) {
        profile_motor_fault(axis,ARM_PROFILE_FOLLOW);
        return;
    }
    if ((int32_t)(now_ms-s->next)<0) return;
    if (now_ms-s->next>55U) { profile_motor_fault(axis,ARM_PROFILE_FEED); return; }
    float handoff=axis==ARM_AXIS_R ? .60f : 2.5f;
    const uint8_t guarding=(axis==ARM_AXIS_Z && lift.active && lift.arch_phase==ARCH_GUARDED);
    if (guarding) handoff=.18f; /* yield early to FD only on a late horizontal axis */
    arm_ref_t ref=arm_stream_at(s,elapsed);
    /* Short shaped moves can have a low-speed gap between impulses. Only
     * take over when the final delayed S-curve has reached its falling half. */
    const float final_half=s->extension ? fmaxf(.5f*s->curve.total,
            s->extend_at+.5f*s->extension->total) : s->shaper.total-.5f*s->curve.total;
    uint8_t terminal=elapsed>=final_half && s->curve.dir*ref.a<=.001f;
    float signed_rem=s->curve.dir*(r->target_mm-r->pos_mm);
    if (!s->curve.total || (terminal && signed_rem<=handoff)) {
        profile_send(axis,now_ms,remaining);
        return;
    }
    float over_limit=axis==ARM_AXIS_R ? 4.5f : 5.0f;
    if (elapsed>arm_stream_end(s)+.65f || signed_rem<-over_limit) {
        profile_motor_fault(axis,ARM_PROFILE_FOLLOW);
        return;
    }
    float v_prev=s->previous;
    float vel=arm_velocity_step(s,elapsed,r->pos_mm,g_cfg[axis].min_mm,g_max_mm[axis]);
    float scale=600.f/g_mpr[axis];
    float cap=arm_speed_envelope(r->pos_mm,r->target_mm,g_cfg[axis].min_mm,
                                 g_max_mm[axis],s->curve.dir,s->a_max);
    if (guarding) {
        /* Budget for the previous setpoint, sample age, feed lease and
         * turn-around even if the task stops directly after this F6. */
        float spare=fmaxf(0.f,r->pos_mm-lift.guard_cmm/100.f-.15f);
        float lag=.055f+.001f*(float)(now_ms-stamp);
        float reserve=lag*s->a_max;
        cap=fminf(cap,sqrtf(2.f*s->a_max*spare+reserve*reserve)-reserve);
    }
    int32_t mag=(int32_t)fminf(floorf(fminf(s->v_max,cap)*scale),
                              fmaxf(1.f,roundf(fabsf(vel)*scale)));
    if (!mag) {
        if (remaining<=handoff) profile_send(axis,now_ms,remaining);
        else profile_fault(axis,ARM_FAULT_LIMIT);
        return;
    }
    int16_t rpm=(int16_t)(s->curve.dir*g_cfg[axis].dir_sign<0 ? -mag : mag);
    float rpm_delta=fabsf((float)mag-roundf(fabsf(v_prev)*scale));
    float a_limit=s->curve.down_jerk && mag<profiles[axis].last_stream_rpm_x10 ? 1700.f:s->a_max;
    uint16_t ramp=(uint16_t)fminf(roundf(a_limit*60.f/g_mpr[axis]),fmaxf(1.f,rpm_delta*5.f));
    HAL_StatusTypeDef result=motor_bus_arm_feed(addr,rpm,ramp);
    if (result==HAL_OK) {
        s->next+=ARM_SAMPLE_MS;
        s->sent=1U;
        profiles[axis].last_stream_rpm_x10=(uint16_t)mag;
    } else if (result!=HAL_BUSY) profile_motor_fault(axis,ARM_PROFILE_LOCK_FAIL);
}

static void start_stream(uint8_t axis,uint32_t now_ms,uint32_t sample_ms,float duration)
{
    arm_axis_rt_t *r=&g[axis];
    axis_stream_t *s=&axis_stream[axis];
    arm_profile_t *p=&profiles[axis];
    if (!envelope_ok(axis,r->target_mm) || (axis==ARM_AXIS_R && !arm_can_start_r()) ||
        safety_is_estop() || (axis_stop_pending&(1U<<axis))) {
        profile_fault(axis,ARM_FAULT_ABORTED);
        return;
    }
    arm_stretch_axis(s,duration);
    s->epoch=s->next=now_ms;
    s->over_current=0;
    s->started=1U;
    if (axis==ARM_AXIS_Z) motor_bus_arm_monitor_current(ARM_Z_MOTOR_ADDR,1U);
    p->phase=AXIS_STREAM; p->goal=r->target_mm; p->still=0U;
    r->move_issued=1U;
    r->deadline_ms=now_ms+(uint32_t)ceilf(2000.f*s->shaper.total)+ARM_MOVE_TIMEOUT_MS;
    stream_command(axis,now_ms,sample_ms,fabsf(r->target_mm-r->pos_mm));
}

/* Use a fresh encoder snapshot. Scale time, keeping
 * position unchanged, v/a/j scale by q, q^2 and q^3 respectively. */
static void prepare_stream(uint8_t axis,uint32_t now_ms,uint32_t sample_ms)
{
    arm_axis_rt_t *r=&g[axis];
    axis_stream_t *s=&axis_stream[axis];
    /* Re-evaluate against the fresh FD_START sample before any F6/FD.
     * The shaper, following error, arrival check and FD use one endpoint. */
    if(axis!=ARM_AXIS_Z) {
        const int32_t amount=(int32_t)roundf(100.f*(axis==ARM_AXIS_R ? g_r_backlash_deg:g_x_backlash_mm));
        profiles[axis].move_dir=logical_flank(axis,r->command_c,r->pos_tenths,amount);
        if(!arm_physical_goal(axis,r->command_c,r->pos_tenths,&r->trim_c)) {
            profile_fault(axis,ARM_FAULT_LIMIT);
            return;
        }
        int32_t physical=r->command_c+r->trim_c;
        r->target_mm=physical/100.f;
        if(axis==ARM_AXIS_X && lift.active) lift.x_goal_c=physical;
        if(!envelope_ok(axis,r->target_mm) || (axis==ARM_AXIS_X && arm_travel_active() &&
           !arm_x_travel_goal(r->command_c,physical))) {
            profile_fault(axis,ARM_FAULT_ABORTED);
            return;
        }
        witness(axis,r->pos_tenths);
    }
    uint8_t loaded=axis==ARM_AXIS_R && !servo_empty_confirmed();
    if(lift.active && loaded) lift.mode=ARM_PRECISION_DROP;
    uint8_t precision=lift.active ? lift.mode : r_precision;
    uint8_t short_move=axis==ARM_AXIS_Z && r->short_drop && r->pos_mm>r->target_mm &&
        r->pos_mm-r->target_mm<=25.0001f && (!lift.active || lift.arch_phase==ARCH_LAND);
    if(short_move && r->short_drop==2U) r->move_speed_mm_s=220.f;
    if (!arm_plan_axis(s,axis,r->pos_mm,r->target_mm,r->move_speed_mm_s,
            r->move_accel_mm_s2,g_mpr[axis],g[ARM_AXIS_X].pos_mm,
            loaded,precision)) {
        profile_motor_fault(axis,ARM_PROFILE_BAD_PARAM);
        return;
    }
    if (axis==ARM_AXIS_Z && lift.active && lift.arch_phase==ARCH_RISE) {
        /* This sample initialized the actual Z trajectory. A READY display
         * value can be several polls older and cannot authorize retraction. */
        lift.rise_origin=r->pos_tenths;
        lift.origin_valid=1U;
    }
    float total=s->shaper.total;
    if(short_move) {
        if(!arm_short_drop(&s->curve,r->pos_mm,r->target_mm,s->v_max) ||
           !arm_shaper_make(&s->shaper,&s->curve,ARM_R_ZV_FN_HZ,1)) {
            profile_motor_fault(axis,ARM_PROFILE_BAD_PARAM);
            return;
        }
        s->a_max=2600.f;
        total=s->curve.total;
    }
    if(lift.active) {
        if(axis==0 && lift.arch_phase==ARCH_GUARDED)
            total=fmaxf(total,.001f*(float)(int32_t)(lift.finish-now_ms)+.175f);
        else if(axis!=0) total=fmaxf(total,lift.duration-(uint32_t)(now_ms-lift.start)*.001f);
        uint32_t end=now_ms+(uint32_t)ceilf(1000.f*total);
        if((int32_t)(end-lift.finish)>0) lift.finish=end;
    }
    start_stream(axis,now_ms,sample_ms,total);
}

static void profile_complete(uint8_t axis, uint32_t now_ms)
{
    arm_axis_rt_t *r = &g[axis];
    if (motor_bus_arm_end(g_cfg[axis].addr, 0U) != HAL_OK) {
        profile_motor_fault(axis, ARM_PROFILE_END_ERR);
        return;
    }
    int8_t done_dir=profiles[axis].move_dir;
    memset(&axis_stream[axis],0,sizeof(axis_stream[axis]));
    memset(&profiles[axis], 0, sizeof(profiles[axis]));
    r->move_issued = 0U;
    r->flags &= (uint8_t)~ARM_FLAG_MOVING;
    r->flags |= ARM_FLAG_ARRIVED;
    if(axis!=ARM_AXIS_Z) {
        if(done_dir) last_dir[axis]=done_dir;
        held[axis].command=r->command_c;
        held[axis].trim=r->trim_c;
        held[axis].raw=r->pos_tenths;
        held[axis].valid=1;
    }
    r->next_pos_ms = now_ms;
    r->state = ARM_STATE_READY;
}

/* Dwell uses the encoder timestamps and peak-to-peak range, never repeated
 * reads of the same cached position or a chain of small drifting steps. */
static uint8_t profile_settled(uint8_t axis, int32_t pos, uint32_t sample_ms, float error)
{
    arm_profile_t *p = &profiles[axis];
    /* Arrival without bit 1 needs both a stable window and a small error. */
    float quiet=axis_stream[axis].precision ? ARM_PRECISION_QUIET : ARM_TRANSIT_QUIET;
    if (error > (axis == ARM_AXIS_R ? quiet : .40f)) {
        p->still = 0U;
        return 0U;
    }
    if (p->still && sample_ms == p->sample_ms) return 0U;
    if (pos < p->low) p->low = pos;
    if (pos > p->high) p->high = pos;
    if (!p->still || sample_ms - p->sample_ms > FD_DWELL_GAP_MS ||
        (float)((int64_t)p->high - p->low) * g_mpr[axis] > 0.10f * ARM_TENTHS_PER_REV) {
        p->still = 1U;
        p->low = p->high = pos;
        p->since_ms = sample_ms;
    }
    p->sample_ms = sample_ms;
    return sample_ms - p->since_ms >= (axis == ARM_AXIS_R ? R_DWELL_MS : FD_DWELL_MS);
}

void profile_move(uint8_t axis, uint32_t now_ms)
{
    const uint8_t addr = g_cfg[axis].addr;
    arm_axis_rt_t *r = &g[axis];
    int32_t z_ticks;
    uint32_t z_age;
    uint8_t safe = axis != ARM_AXIS_R || arm_z_safe_for_rotate();
    /* A fresh Z reply may precede the next READY position refresh. */
    if (axis == ARM_AXIS_R) {
        uint8_t have_z = motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR, &z_ticks, &z_age);
        arm_profile_t *rot = &profiles[ARM_AXIS_R];
        if (have_z) {
            rot->verified = z_ticks;
            rot->verified_ms = now_ms-z_age;
            rot->has_start = 1U;
        } else if (rot->has_start && g[ARM_AXIS_Z].state == ARM_STATE_MOVING &&
                   profiles[ARM_AXIS_Z].phase == FD_WAIT) {
            /* The Z FD ACK explicitly purges its pre-command cache.
             * Bridge that purge only, without refreshing the sample age. */
            z_ticks = rot->verified;
            z_age = now_ms-rot->verified_ms;
            have_z = 1U;
        }
        uint32_t z_limit = profiles[axis].owned ? 220U : 40U;
        if (!have_z || z_age > z_limit) {
            (void)motor_bus_x42s_request_position(ARM_Z_MOTOR_ADDR);
            if (profiles[axis].phase == FD_IDLE) {
                profiles[axis].phase = FD_START;
                profiles[axis].begin_ms = now_ms;
                r->deadline_ms = now_ms + ARM_MOVE_TIMEOUT_MS;
            }
            if (!profiles[axis].owned && safe && now_ms-profiles[axis].begin_ms < 400U &&
                !safety_is_estop() && envelope_ok(axis,r->target_mm) && !(axis_stop_pending & (1U<<axis))) return;
            profile_fault(axis, ARM_FAULT_ABORTED);
            return;
        }
        if (z_age >= 20U && g[ARM_AXIS_Z].state == ARM_STATE_READY)
            (void)motor_bus_x42s_request_position(ARM_Z_MOTOR_ADDR);
        if (!z_encoder_at_rotation_height(z_ticks)) safe = 0U;
    }
    if (!safe || safety_is_estop() || !envelope_ok(axis,r->target_mm) || (axis_stop_pending & (1U<<axis))) {
        profile_fault(axis, ARM_FAULT_ABORTED);
        return;
    }
    arm_profile_t *p = &profiles[axis];
    if (p->phase == FD_IDLE) {
        p->phase = FD_START;
        p->begin_ms = r->next_arrive_ms = now_ms;
        r->deadline_ms = now_ms + ARM_MOVE_TIMEOUT_MS;
    }
    if ((int32_t)(now_ms-r->deadline_ms) >= 0) {
        profile_fault(axis, ARM_FAULT_TIMEOUT);
        return;
    }
    if (!p->owned) {
        if (axis==ARM_AXIS_R)
            motor_bus_rotation_floor(g[0].zero_raw,(int32_t)roundf(g_mpr[0]*100.f),
                                     (int32_t)roundf(g_r_safe_z_mm*100.f));
        HAL_StatusTypeDef status = motor_bus_arm_begin(addr);
        if (status == HAL_BUSY) return;
        if (status != HAL_OK) { profile_motor_fault(axis, ARM_PROFILE_BEGIN_ERR); return; }
        p->owned = 1U;
        motor_bus_arm_poll_start(addr, FD_POLL_MS, 0U);
        if (axis_stop_pending & (1U<<axis)) { profile_fault(axis, ARM_FAULT_ABORTED); return; }
    }
    HAL_StatusTypeDef bus = motor_bus_arm_ready(addr);
    if (!current_guard(axis,now_ms)) return;
    if (bus == HAL_ERROR) { profile_motor_fault(axis, ARM_PROFILE_READY_ERR); return; }
    if (!axis && axis_stream[0].started) motor_bus_z_renew();
    if (p->phase == FD_ACK) {
        if (bus != HAL_OK) return; /* sole outstanding FD, including retries */
        /* Transition to FD_WAIT before purging position cache so higher-priority
         * ChassisTask cannot observe a purged cache while phase is still FD_ACK. */
        p->phase = FD_WAIT;
        p->settle_ms += now_ms;
        p->arrived_seen = 0U;
        p->begin_ms = now_ms;
        p->still = 0U;
        motor_bus_arm_poll_start(addr, axis_stream[axis].curve.down_jerk ? 4U:FD_POLL_MS, 1U);
    }
    uint8_t mf = 0U;
    int32_t pos=0;
    uint32_t age = 0U, status_age = 0U;
    /* The cache returns age, not timestamp. Keep the tick and that read
     * together so a tick interrupt cannot make one bad frame look like two. */
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    uint8_t valid = motor_bus_x42s_get_position(addr, &pos, &age);
    uint32_t sample_ms = valid ? HAL_GetTick()-age : 0U;
    uint8_t flags = motor_bus_x42s_get_status_flags(addr, &mf, &status_age);
    uint32_t status_ms = flags ? HAL_GetTick() - status_age : 0U;
    __set_PRIMASK(key);
    if (flags) p->mf = mf;
    if (flags && status_age <= FD_FRESH_MS) {
        if ((mf & 0x09U) == 1U) {
            p->bad_status = 0U;
        } else if (!p->bad_status) {
            p->bad_status = 1U;
            p->bad_status_ms = status_ms;
            p->still = 0U;
            motor_bus_arm_recheck_status(addr);
        } else if (status_ms != p->bad_status_ms) {
            profile_motor_fault(axis, (mf & 0x08U) ? ARM_PROFILE_MF_STALL_PROT : ARM_PROFILE_MF_DISABLED);
            return;
        }
    }
    if (now_ms - p->begin_ms >= FD_STALE_MS) {
        if (!valid || age >= FD_STALE_MS) {
            profile_motor_fault(axis, ARM_PROFILE_POS_STALE);
            return;
        }
        if (!flags || status_age >= FD_STALE_MS) {
            profile_motor_fault(axis, ARM_PROFILE_STATUS_STALE);
            return;
        }
    }
    if (p->phase==AXIS_STREAM && (!valid || age>110U)) {
        profile_motor_fault(axis,ARM_PROFILE_POS_STALE);
        return;
    }
    if (axis==ARM_AXIS_Z && p->phase==FD_WAIT && now_ms-p->begin_ms>110U && (!valid || age>110U)) {
        profile_motor_fault(axis,ARM_PROFILE_POS_STALE);
        return;
    }
    if (!valid || age>FD_FRESH_MS) return;
    int64_t rel = (int64_t)pos-r->zero_raw;
    if (rel < INT32_MIN || rel > INT32_MAX) { profile_fault(axis, ARM_FAULT_LIMIT); return; }
    if(axis==ARM_AXIS_Z || axis==ARM_AXIS_X) {
        p->verified=pos;
        p->verified_ms=sample_ms;
        p->has_start=1;
    }
    r->pos_tenths = pos;
    r->pos_mm = arm_tenths_to_mm(axis, (int32_t)rel);
    if(p->marked) witness(axis,pos);
    if (axis==ARM_AXIS_Z && lift.active && lift.arch_phase==ARCH_GUARDED &&
        !z_encoder_at_height(pos,lift.guard_cmm)) {
        profile_fault(axis,ARM_FAULT_LIMIT);
        return;
    }
    const float tol = axis == ARM_AXIS_R ? 0.0f : PROFILE_LIMIT_TOL;
    if (r->pos_mm < g_cfg[axis].min_mm - tol || r->pos_mm > g_max_mm[axis] + tol ||
        r->target_mm < g_cfg[axis].min_mm || r->target_mm > g_max_mm[axis]) {
        profile_fault(axis, ARM_FAULT_LIMIT);
        return;
    }
    if (bus != HAL_OK) return;
    /* Subtract in encoder units before converting back. For example,
     * float(90.30) - 90 can exceed the inclusive 0.30 degree boundary.
     * Preserve non-centesimal targets clamped to a measured travel limit. */
    const int32_t pitch_c = (int32_t)roundf(g_mpr[axis] * 100.0f);
    const int32_t goal_c = (int32_t)roundf(r->target_mm * 100.0f);
    const int64_t delta = rel * g_cfg[axis].dir_sign * pitch_c - (int64_t)goal_c * 3600;
    const float error = r->target_mm == goal_c / 100.0f
                      ? fabsf((float)delta) / (100.0f * ARM_TENTHS_PER_REV)
                      : fabsf(r->pos_mm - r->target_mm);
    /* FD starts inside 2.5 mm. During descent, a subsequent divergence
     * beyond 3.5 mm is a collision even after the last F6 was acknowledged. */
    if (p->phase==FD_WAIT && axis==ARM_AXIS_Z && axis_stream[axis].curve.dir<0.f &&
        error>7.0f) {
        profile_motor_fault(axis,ARM_PROFILE_FOLLOW);
        return;
    }
    if (p->phase==AXIS_STREAM) {
        if (p->bad_status || !flags || status_age>FD_FRESH_MS) {
            if (p->bad_status) return;
            profile_motor_fault(axis,ARM_PROFILE_STATUS_STALE);
            return;
        }
        stream_command(axis,now_ms,sample_ms,error);
        return;
    }
    if (!flags || status_age>FD_FRESH_MS || p->bad_status) return;
    if (p->phase==FD_START) {
        /* A new stream may wait almost 60 ms for its staggered status
         * slot. Never spend that beat on a nearly expired first sample. */
        /* Standalone concurrent Z/R uses the same staggered status
         * slots. Refresh before accepting a first 100 ms idle sample. */
        if (status_age>70U) {
            motor_bus_arm_recheck_status(addr);
            return;
        }
        if (age>30U) { (void)motor_bus_x42s_request_position(addr); return; }
        prepare_stream(axis,now_ms,sample_ms);
        return;
    }
    if (p->phase == FD_WAIT) {
        /* If an F6->FD handoff leaves R or X parked outside quiet error (e.g.
         * slight overshoot at 200 deg), issue a clean stationary FD re-lock instead
         * of waiting 8 s until ARM_FAULT_TIMEOUT (0x01). */
        if (axis != ARM_AXIS_Z && p->relock_count < 4U) {
            float quiet = axis == ARM_AXIS_R
                ? (axis_stream[axis].precision ? ARM_PRECISION_QUIET : ARM_TRANSIT_QUIET)
                : .40f;
            uint32_t waited = now_ms - p->relock_ms;
            if (error > quiet && waited >= 450U && ((mf & 0x02U) || waited >= 650U)) {
                const float pitch = g_mpr[axis];
                const int64_t raw = (int64_t)r->zero_raw + profile_goal_ticks(axis, r->target_mm);
                if (raw < INT32_MIN || raw > INT32_MAX) {
                    profile_fault(axis, ARM_FAULT_LIMIT);
                    return;
                }
                float a_eff = axis_stream[axis].a_max > 0.f
                    ? axis_stream[axis].a_max : g_cfg[axis].accel_mm_s2;
                uint16_t ramp = (uint16_t)fmaxf(1.f, roundf(a_eff * 60.f / pitch));
                uint16_t lock_rpm = (axis == ARM_AXIS_R) ? 60U : 35U;
                HAL_StatusTypeDef st = motor_bus_arm_lock(addr, (int32_t)raw, lock_rpm, ramp);
                if (st == HAL_OK) {
                    p->phase = FD_ACK;
                    p->settle_ms = 0U;
                    p->relock_ms = now_ms;
                    p->relock_count++;
                    return;
                }
                if (st != HAL_BUSY) {
                    profile_motor_fault(axis, ARM_PROFILE_LOCK_FAIL);
                    return;
                }
            }
        }
        /* Staggered reads can pair bit 1 with a pre-arrival position. */
        if (axis == ARM_AXIS_R) {
            /* A drive arrival bit cannot waive the independent R dwell. */
            if ((int32_t)(sample_ms-p->settle_ms) < 0 ||
                (int32_t)(status_ms-p->settle_ms) < 0 ||
                !profile_settled(axis,pos,sample_ms,error)) return;
        } else if ((mf & 0x02U) && error <= .45f) {
            if (!p->arrived_seen) {
                p->arrived_seen = 1U;
                p->arrived_ms = status_ms;
            }
            if ((int32_t)(now_ms-age-p->arrived_ms) < 0) return;
        } else {
            p->arrived_seen = 0U;
            if ((int32_t)(now_ms-age-p->settle_ms) < 0 ||
                !profile_settled(axis, pos, now_ms-age, error)) return;
        }
    }

    profile_complete(axis,now_ms);
}

