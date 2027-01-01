#include "arm_internal.h"

arch_t lift;

/* Called again by the UART3 owner just before launching a Z frame.
 * Once the downward prefix is authorized, loss of a witness revokes
 * motion, including a queued FD or the still-running joined tail. */
uint8_t arm_tray_interlock_ok(void)
{
    return !lift.active || !(lift.cmd.flags&ARM_ARCH_WAIT_TRAY) ||
           lift.arch_phase<ARCH_GUARDED || servo_tray_ready(lift.cmd.tray_pos);
}

static void close_arch(void)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(lift.cmd.flags&ARM_ARCH_WAIT_TRAY) servo_tray_release();
    lift.active=0;
    __set_PRIMASK(key);
}
void leave_group(uint8_t axis)
{
    if(!lift.active) return;
    if(axis!=ARM_AXIS_Z) motor_bus_z_hold();
    motor_bus_arch_schedule(0);
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    axis_stop_pending|=(uint8_t)(lift.launched&~(1U<<axis));
    close_arch();
    __set_PRIMASK(key);
}
static void lift_axis(uint8_t i)
{
    if (g[i].state!=ARM_STATE_READY || !g[i].homed || axis_stop_pending || safety_is_estop()) {
        if (lift.arch_phase && !g[i].fault && !axis_stop_pending && !safety_is_estop())
            profile_fault(i,ARM_FAULT_ABORTED);
        else leave_group(i);
        return;
    }
    int32_t dest=(!i && lift.arch_phase==ARCH_RISE) ?
                 (int32_t)lift.cmd.z_cruise_cmm : lift.cmd.target[i];
    arm_begin_move(i,dest,lift.cmd.speed[i],lift.cmd.accel[i],lift.cmd.flags);
    if (g[i].state!=ARM_STATE_MOVING) {
        if (lift.arch_phase && !g[i].fault) profile_fault(i,ARM_FAULT_ABORTED);
        else leave_group(i);
        return;
    }
    lift.launched|=(uint8_t)(1U<<i);
}

/* Solve the nominal first crossing. Real triggers always use the encoder. */
static float crossing(const arm_scurve_t *z,float height)
{
    if (height<=z->start) return 0.f;
    float lo=0.f,hi=z->total;
    for (unsigned k=0;k<14;k++) {
        float mid=.5f*(lo+hi);
        if (arm_scurve_at(z,mid).p>=height) hi=mid; else lo=mid;
    }
    return hi;
}

void start_lift(const arm_lift_cmd_t *cmd,uint32_t now)
{
    lift.cmd=*cmd;
    lift.arch_phase=ARCH_RISE;
    lift.start=now;
    lift.origin_valid=0U;
    lift.launched=0;
    uint8_t have_x=arm_preview_goal(1,cmd->target[1],&lift.x_goal_c);
    lift.active=1;
    if(!have_x) {
        profile_fault(0,ARM_FAULT_LIMIT);
        return;
    }
    if (lift.arch_phase) {
        int32_t floor=(int32_t)roundf(g_r_safe_z_mm*100.f);
        int32_t vertical=cmd->target[0]+cmd->z_vertical_margin_cmm;
        if (cmd->target[0]<cmd->z_cruise_cmm && vertical>floor) floor=vertical;
        lift.guard_cmm=floor;
    }
    uint8_t loaded=!servo_empty_confirmed();
    lift.mode=((cmd->flags&2U) && !loaded) ? ARM_FAST_TRANSIT : ARM_PRECISION_DROP;
    lift.gate=fmaxf(cmd->z_gate_cmm/100.f,g_r_safe_z_mm);
    lift.clear=lift.x_goal_c<g[1].pos_mm*100.f ?
        fminf(lift.gate,g[0].pos_mm+ARM_LIFT_CLEAR_MM) : lift.gate;
    axis_stream_t plan;
    arm_scurve_t z={0};
    float end=0.f;
    for (uint8_t a=0;a<3;a++) {
        int32_t physical=cmd->z_cruise_cmm;
        if(a && !arm_preview_goal(a,cmd->target[a],&physical)) {
            profile_fault(a,ARM_FAULT_LIMIT);
            return;
        }
        float dest=physical/100.f;
        if (!arm_plan_axis(&plan,a,g[a].pos_mm,dest,
            cmd->speed[a] ? cmd->speed[a]/10.f : g_cfg[a].speed_mm_s,
            cmd->accel[a] ? cmd->accel[a] : g_cfg[a].accel_mm_s2,
            g_mpr[a],g[1].pos_mm,loaded,lift.mode)) {
            profile_motor_fault(a,ARM_PROFILE_BAD_PARAM);
            return;
        }
        if (a==0) z=plan.curve;
        float offset=a==0 ? 0.f : crossing(&z,a==1 ? lift.clear : lift.gate);
        end=fmaxf(end,offset+plan.shaper.total);
    }
    lift.duration=end;
    lift.finish=now+(uint32_t)ceilf(end*1000.f);
    /* Start the tray concurrently with the rise, even without bit 0. */
    if(cmd->flags&ARM_ARCH_WAIT_TRAY) {
        if(axis_stop_pending && !safety_is_estop()) {
            leave_group(0U);
            return;
        }
        if(axis_stop_pending || !servo_tray_start(cmd->tray_pos,cmd->tray_speed)) {
            profile_fault(0,ARM_FAULT_ABORTED);
            return;
        }
    }
    if (lift.arch_phase) motor_bus_arch_schedule(1U);
    lift_axis(0);
}

static uint8_t arch_shrink_clear(int32_t z)
{
    int32_t x;
    uint32_t age;
    if (!lift.origin_valid || !motor_bus_x42s_get_position(ARM_X_MOTOR_ADDR,&x,&age) ||
        age>ARM_FEED_TIMEOUT_MS) return 0U;
    int64_t dz=((int64_t)z-lift.rise_origin)*g_cfg[0].dir_sign*(int32_t)roundf(g_mpr[0]*100.f);
    int64_t dx=((int64_t)x-g[1].zero_raw)*g_cfg[1].dir_sign*(int32_t)roundf(g_mpr[1]*100.f);
    return dz>=3600LL*(int32_t)roundf(ARM_LIFT_CLEAR_MM*100.f) &&
           dx>3600LL*lift.x_goal_c;
}

void lift_gate(uint32_t now)
{
    if (!lift.active) return;
    if (safety_is_estop() || axis_stop_pending || (int32_t)(now-lift.finish)>8000) {
        if (!safety_is_estop() && !axis_stop_pending) profile_fault(0,ARM_FAULT_TIMEOUT);
        else leave_group(3U);
        return;
    }
    if (lift.launched==7U) return;
    int32_t raw;
    uint32_t age;
    if (!motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR,&raw,&age) || age>45U) {
        (void)motor_bus_x42s_request_position(ARM_Z_MOTOR_ADDR);
        return;
    }
    uint8_t above=z_encoder_at_height(raw,(int32_t)roundf(lift.gate*100.f));
    if (!(lift.launched&2U) && (above || arch_shrink_clear(raw))) lift_axis(1);
    if (lift.active && !(lift.launched&4U) && above &&
        z_encoder_at_rotation_height(raw) && arm_z_safe_for_rotate()) {
        if (lift.arch_phase && !(lift.cmd.flags&ARM_ARCH_WAIT_TRAY) && (lift.cmd.flags&ARM_TRANSFER_TRAY) &&
            !servo_set_aux_position(SERVO_TRAY_ID,lift.cmd.tray_pos,lift.cmd.tray_speed,0U)) {
            profile_fault(ARM_AXIS_Z,ARM_FAULT_ABORTED);
            return;
        }
        lift_axis(2);
    }
}

/* The waiting position is a real, stop-safe Z target. Until release the
 * driver never sees a command for the final height. Even a delayed or
 * missing X/R acknowledgment can only cause a hold above the floor. */
static uint8_t arch_ready(uint8_t axis)
{
    return g[axis].state==ARM_STATE_READY && (g[axis].flags&ARM_FLAG_ARRIVED) &&
           g[axis].homed && !g[axis].fault;
}

static uint8_t arch_position(uint8_t a,int32_t *raw)
{
    uint32_t age=0;
    uint8_t have=motor_bus_x42s_get_position(g_cfg[a].addr,raw,&age);
    return have && age<=ARM_FEED_TIMEOUT_MS;
}

static uint8_t arch_window(uint8_t axis,int32_t raw,int32_t width)
{
    const int32_t pitch=(int32_t)roundf(g_mpr[axis]*100.f);
    const int64_t delta=((int64_t)raw-g[axis].zero_raw)*g_cfg[axis].dir_sign*pitch-
                        (int64_t)(lift.cmd.target[axis]+g[axis].trim_c)*3600;
    return delta<=3600LL*width && delta>=-3600LL*width;
}

static uint8_t arch_still(uint8_t axis,int32_t raw)
{
    uint32_t age;
    uint8_t mf;
    int32_t band=axis==ARM_AXIS_X ? 45 : (lift.mode==ARM_PRECISION_DROP ? 15:45);
    return arch_ready(axis) && arch_window(axis,raw,band) &&
           motor_bus_x42s_get_status_flags(g_cfg[axis].addr,&mf,&age) &&
           age<=FD_FRESH_MS && (mf&9U)==1U;
}

/* At release the prefix may still be moving. Keep its full deceleration,
 * add a second jerk-limited displacement from rest and keep one F6 owner.
 * The two accelerations have opposite signs during overlap. The prefix
 * velocity decreases from start_at onward, so v1(start_at)+max(v2)
 * on that overlap is a conservative, monotone speed bound. */
static void arch_extend(uint32_t now)
{
    axis_stream_t *s=&axis_stream[ARM_AXIS_Z];
    const float target=lift.cmd.target[0]/100.f;
    const float start=s->curve.goal;
    const float a=.98f*s->a_max;
    const float tj=fminf(.055f,fmaxf(.030f,.18f*sqrtf((start-target)/s->a_max)));
    if (!arm_scurve_plan(&lift.tail,start,target,s->v_max,a,a/tj)) {
        profile_motor_fault(0,ARM_PROFILE_BAD_PARAM);
        return;
    }
    float end=s->curve.total;
    float begin=fmaxf((s->next-s->epoch)*.001f,.5f*(end+s->curve.duration[3]));
    float lo=begin, hi=fmaxf(begin,end);
    if (begin<end && s->curve.peak_v+lift.tail.peak_v>s->v_max) {
        for (unsigned k=0;k<12;k++) {
            float t=.5f*(lo+hi);
            float v1=fabsf(arm_scurve_at(&s->curve,t).v);
            float v2=fabsf(arm_scurve_at(&lift.tail,fminf(end-t,.5f*lift.tail.total)).v);
            if (v1+v2>s->v_max) lo=t; else hi=t;
        }
        begin=hi;
    }
    s->extension=&lift.tail;
    s->extend_at=begin;
    g[0].target_mm=profiles[0].goal=target;
    g[0].deadline_ms=now+ARM_MOVE_TIMEOUT_MS+(uint32_t)ceilf(arm_stream_end(s)*1000.f);
    lift.finish=s->epoch+(uint32_t)ceilf(arm_stream_end(s)*1000.f);
    lift.arch_phase=ARCH_LAND;
}

static void arch_descend(uint32_t now,uint8_t early,int32_t raw)
{
    int32_t target=lift.cmd.target[0];
    if (early) {
        const float measured=arm_tenths_to_mm(ARM_AXIS_Z,raw-g[0].zero_raw);
        const float room=measured-lift.guard_cmm/100.f;
        if (room<=.5f) return;
        float a=lift.cmd.accel[0] ? lift.cmd.accel[0] : g_cfg[0].accel_mm_s2;
        float v=lift.cmd.speed[0] ? lift.cmd.speed[0]*.1f : g_cfg[0].speed_mm_s;
        /* Solve d + tau*sqrt(a*d) <= room. Keep an additional half mm
         * for rounding, drive error and actual arrival qualification. */
        float b=.040f*sqrtf(fminf(a,1500.f));
        float root=sqrtf(room-.50f+b*b)-b;
        float reserve=.50f+.080f*fminf(v,sqrtf(fminf(a,1500.f))*root);
        target=lift.guard_cmm+(int32_t)ceilf(100.f*reserve);
        if (target>=lift.cmd.z_cruise_cmm || measured-target/100.f<=.10f) return;
    }
    lift.arch_phase=early ? ARCH_GUARDED:ARCH_LAND;
    arm_begin_move(0,target,lift.cmd.speed[0],lift.cmd.accel[0],lift.cmd.flags);
    if (g[0].state!=ARM_STATE_MOVING) { profile_fault(0,ARM_FAULT_ABORTED); return; }
    profile_move(0,now); /* no extra ArmTask interval after the measured trigger */
}

void arch_tick(uint32_t now)
{
    if (!lift.active || !lift.arch_phase || safety_is_estop() || axis_stop_pending) return;
    int32_t z=0,x=0,r=0;
    uint8_t z_ok=arch_position(0,&z);
    /* The prefix may already be in FD hold while X/R are still active.
     * A released F6 owner has no feed lease. Keep independent encoder and
     * drive-status witnesses on this axis until the whole transfer ends. */
    if (arch_ready(0)) {
        uint8_t mf;
        uint32_t age;
        if (!z_ok) { profile_motor_fault(0,ARM_PROFILE_POS_STALE); return; }
        if (!motor_bus_x42s_get_status_flags(ARM_Z_MOTOR_ADDR,&mf,&age) || age>FD_FRESH_MS) {
            profile_motor_fault(0,ARM_PROFILE_STATUS_STALE);
            return;
        }
        if ((mf&9U)!=1U) {
            profile_motor_fault(0,(mf&8U) ? ARM_PROFILE_MF_STALL_PROT : ARM_PROFILE_MF_DISABLED);
            return;
        }
        if (lift.arch_phase!=ARCH_LAND && !z_encoder_at_height(z,lift.guard_cmm)) {
            profile_fault(0,ARM_FAULT_LIMIT);
            return;
        }
    }
    if (lift.arch_phase==ARCH_RISE && arch_ready(0) && z_ok &&
        z_encoder_at_height(z,lift.cmd.z_cruise_cmm-50) &&
        z_encoder_at_height(z,lift.guard_cmm))
        lift.arch_phase=ARCH_CRUISE;
    if(!arm_tray_interlock_ok()) { profile_fault(0,ARM_FAULT_ABORTED); return; }
    if (lift.launched!=7U) return;
    /* Hold the true cruise endpoint. No early guard, final FD or
     * extension may be manufactured from a stale or moving tray. */
    if(lift.arch_phase==ARCH_CRUISE && (lift.cmd.flags&ARM_ARCH_WAIT_TRAY) &&
       !servo_tray_ready(lift.cmd.tray_pos)) return;
    uint8_t x_ok=arch_position(1,&x), r_ok=arch_position(2,&r);
    uint8_t ready=x_ok && r_ok && arch_still(1,x) && arch_still(2,r);
    if (lift.arch_phase==ARCH_LAND) {
        if (!ready) { profile_fault(0,ARM_FAULT_ABORTED); return; }
        if (arch_ready(0)) { motor_bus_arch_schedule(0U); close_arch(); }
        return;
    }
    if (lift.arch_phase==ARCH_GUARDED) {
        if (z_ok && !z_encoder_at_height(z,lift.guard_cmm)) {
            profile_fault(0,ARM_FAULT_LIMIT);
            return;
        }
        if (!ready) return;
        if (profiles[0].phase==AXIS_STREAM && z_ok) arch_extend(now);
        else if (arch_ready(0) && z_ok) arch_descend(now,0U,z);
        return;
    }
    if (lift.arch_phase!=ARCH_CRUISE || !z_ok) return;
    if (ready) {
        if (lift.cmd.target[0]==lift.cmd.z_cruise_cmm) {
            motor_bus_arch_schedule(0U);
            close_arch();
        }
        else arch_descend(now,0U,z);
    } else if ((lift.cmd.flags&ARM_ARCH_EARLY_DROP) && lift.cmd.target[0]<lift.cmd.z_cruise_cmm &&
               x_ok && r_ok && arch_window(1,x,lift.cmd.z_drop_x_window_cmm) &&
               arch_window(2,r,lift.cmd.z_drop_r_window_cdeg)) {
        arch_descend(now,1U,z);
    }
}

