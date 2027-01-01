#include "arm_internal.h"

/* Only Z uses the F429 seeker. The drive never owns a homing profile.
 * Times use fresh bus groups and positive command acknowledgements. */
enum {
    Z_SEEK = 2, Z_RETURN = 3, Z_ZERO = 4,
    Z_DONE = 5, Z_PRECHECK = 7, Z_BRAKE = 8,
    Z_ACK_ERROR = 0x82, Z_NO_FEEDBACK = 0x87, Z_TIMEOUT = 0x88,
    Z_UNSTABLE = 0x8A, Z_RETURN_TIMEOUT = 0x8B, Z_OVER_RETURN = 0x8C,
    Z_ZERO_ERROR = 0x8D, Z_ABORTED = 0x8E, Z_FALL = 0x8F,
    Z_TRIP_DISABLED = 0x92, Z_DISABLED = 0x93, Z_PROTECTED = 0x94
};
static struct {
    uint8_t active, detail, count;
    uint16_t retreat_cmm, cruise_ma;
    uint32_t entered, last_ms, sample, pos_seq, window_ms;
    int32_t pos_start, peak, low, high, contact, pos_top, pos_backoff;
} zs;

static void z_fault(uint8_t detail)
{
    arm_axis_rt_t *a = &g[ARM_AXIS_Z];
    (void)motor_bus_z_end(1U); /* invalidate the mailbox, then priority FE */
    zs.active = 0U;
    zs.detail = detail;
    a->home_detail=detail;
    a->homed=0U;
    a->flags &= (uint8_t)~(ARM_FLAG_HOMED | ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
    a->fault = detail == Z_ABORTED ? ARM_FAULT_ABORTED :
        (detail == Z_TIMEOUT || detail == Z_RETURN_TIMEOUT ? ARM_FAULT_TIMEOUT : ARM_FAULT_MOTOR);
    a->state = ARM_STATE_FAULT;
}

static void z_enter(uint8_t stage, uint32_t now_ms, HAL_StatusTypeDef sent)
{
    if (sent != HAL_OK) {
        z_fault(Z_ACK_ERROR);
        return;
    }
    zs.detail = stage;
    zs.count = 0U;
    zs.entered = zs.last_ms = now_ms;
    zs.sample = zs.pos_seq = 0U;
}

static void z_begin(void)
{
    arm_axis_rt_t *a = &g[ARM_AXIS_Z];
    memset(&zs, 0, sizeof(zs));
    zs.active = 1U;
    a->flags &= (uint8_t)~(ARM_FLAG_HOMED | ARM_FLAG_ARRIVED | ARM_FLAG_MOVING);
    a->homed=0U;
    a->move_issued = 0U;
    a->state = ARM_STATE_HOMING;
    a->fault = ARM_FAULT_NONE;
    /* motor_bus_z_begin queues 0E atomically, before the first 3A. */
    z_enter(Z_PRECHECK, HAL_GetTick(), motor_bus_z_begin());
}

/* Widen before subtracting signed multi-turn encoder values. */
static float z_distance(int32_t to, int32_t from)
{
    return (float)((int64_t)to - from) * (float)ARM_Z_DIR_SIGN *
           g_mpr[ARM_AXIS_Z] / ARM_TENTHS_PER_REV;
}

static void z_check_position(int32_t pos)
{
    g[ARM_AXIS_Z].pos_tenths = pos;
    if (zs.detail == Z_SEEK) {
        if (z_distance(pos, zs.peak) > 0.0f) zs.peak = pos;
        if (z_distance(zs.peak, pos) > 3.0f) z_fault(Z_FALL);
    } else if (zs.detail == Z_BRAKE || zs.detail == Z_RETURN) {
        float mm = z_distance(zs.detail == Z_BRAKE ? zs.contact : zs.pos_top, pos);
        zs.retreat_cmm = mm <= 0.0f ? 0U :
            (mm >= 655.35f ? 65535U : (uint16_t)(mm * 100.0f + 0.5f));
        if (mm > (zs.detail==Z_BRAKE ? 1.5f : 2.2f) || z_distance(zs.contact, pos) > 3.0f)
            z_fault(Z_OVER_RETURN);
        else if (mm < -0.25f)
            z_fault(Z_UNSTABLE);
    }
}

static void z_contact(const motor_bus_z_feedback_t *s, uint32_t now_ms)
{
    int32_t pos = s->position;
    uint32_t elapsed=s->sampled_ms-s->command_ms;
    /* Current is paired with this sample in the DMA owner. Learn the
     * cruise baseline only while clearly moving. No current-only home. */
    if (s->rpm_abs_x10>50U && s->phase_ma && s->phase_ma<ARM_Z_SEEK_CURRENT_MA)
        zs.cruise_ma=zs.cruise_ma ? (uint16_t)((7U*zs.cruise_ma+s->phase_ma)/8U) : s->phase_ma;
    uint8_t spike=s->phase_ma>=ARM_Z_SEEK_CURRENT_MA &&
                  s->phase_ma>zs.cruise_ma+ARM_Z_SEEK_DELTA_MA;
    uint8_t early=elapsed<ARM_Z_SEEK_RAMP_MS;
    if (s->rpm_abs_x10>50U || (early &&
            (!spike || fabsf(z_distance(pos,zs.pos_start))>=.30f))) {
        zs.count=0U;
        return;
    }
    if (pos < zs.low) zs.low = pos;
    if (pos > zs.high) zs.high = pos;
    /* Whole-window span, not just a small increment on each tick. */
    if (!zs.count || fabsf(z_distance(zs.high, zs.low)) >= 0.15f) {
        zs.window_ms = s->sampled_ms;
        zs.low = zs.high = pos;
        zs.count = 1U;
        return;
    }
    ++zs.count;
    if (zs.count >= 3U && (uint32_t)(s->sampled_ms - zs.window_ms) >=
        (spike ? ARM_Z_SEEK_CONTACT_MS : ARM_Z_CONTACT_FALLBACK_MS)) {
        zs.contact = pos;
        z_enter(Z_BRAKE, now_ms, motor_bus_x42s_stop(ARM_Z_MOTOR_ADDR, 0U));
    }
}

static void z_brake(const motor_bus_z_feedback_t *s, uint32_t now_ms)
{
    if ((uint32_t)(s->sampled_ms - s->command_ms) < ARM_Z_SEEK_SETTLE_MS ||
        s->rpm_abs_x10 > 5U) {
        zs.count = 0U;
        return;
    }
    if (!zs.count || fabsf(z_distance(s->position, zs.pos_top)) >= 0.10f) {
        zs.count = 1U;
        zs.pos_top = s->position;
        return;
    }
    zs.pos_top = s->position;
    int64_t goal = (int64_t)zs.pos_top - arm_mm_to_tenths(ARM_AXIS_Z, ARM_Z_ZERO_OFFSET_MM);
    if (goal > INT32_MAX || goal < -INT32_MAX ||
        z_distance(zs.contact, zs.pos_top) + ARM_Z_ZERO_OFFSET_MM > 3.0f) {
        z_fault(Z_UNSTABLE);
        return;
    }
    zs.pos_backoff = (int32_t)goal;
    uint16_t rpm_x10 = (uint16_t)(ARM_Z_HOMING_SLOW_MM_S * 600.0f / g_mpr[ARM_AXIS_Z] + 0.5f);
    z_enter(Z_RETURN, now_ms, motor_bus_z_backoff_absolute(zs.pos_backoff, rpm_x10));
}

static void z_poll(void)
{
    arm_axis_rt_t *a = &g[ARM_AXIS_Z];
    motor_bus_z_feedback_t s;
    motor_bus_z_feedback(&s);
    uint32_t now_ms = HAL_GetTick(); /* a bus preemption may be newer than the arm tick */
    if (s.phase_ma>=ARM_Z_CRASH_CURRENT_MA ||
        (zs.cruise_ma && s.phase_ma>=zs.cruise_ma+ARM_Z_CRASH_DELTA_MA)) { z_fault(0x95); return; }
    if (s.bad_flags) {
        z_fault(s.bad_flags == 9U ? Z_TRIP_DISABLED :
                (s.bad_flags == 8U ? Z_PROTECTED : Z_DISABLED));
        return;
    }
    if (s.cancelled || safety_is_estop()) { z_fault(Z_ABORTED); return; }
    if (s.stale) { z_fault(Z_NO_FEEDBACK); return; }
    if (s.failed) { z_fault(Z_ACK_ERROR); return; }
    if (s.command_pending) {
        if ((uint32_t)(now_ms - zs.entered) >= 100U) z_fault(Z_ACK_ERROR);
        return;
    }
    /* Inspect a matched 36 immediately even if the 35 reply is lost. */
    if (s.pos_seq != zs.pos_seq) {
        zs.pos_seq = s.pos_seq;
        z_check_position(s.latest_pos);
        if (!zs.active) return;
    }
    uint32_t elapsed = now_ms - s.command_ms;
    if (zs.detail == Z_SEEK && elapsed >= ARM_Z_SEEK_TIMEOUT_MS) { z_fault(Z_TIMEOUT); return; }
    if (zs.detail == Z_BRAKE && elapsed >= 800U) { z_fault(Z_UNSTABLE); return; }
    if (zs.detail == Z_RETURN && elapsed >= ARM_Z_SEEK_BACKOFF_MS) { z_fault(Z_RETURN_TIMEOUT); return; }
    if (zs.detail == Z_ZERO && elapsed >= ARM_ZERO_WAIT_MS) { z_fault(Z_ZERO_ERROR); return; }
    if ((uint32_t)(now_ms - zs.last_ms) >= 100U) { z_fault(Z_NO_FEEDBACK); return; }
    if (!s.sample || s.sample == zs.sample || s.sample_pos_seq != s.pos_seq) return;
    if (s.sample != zs.sample + 1U || (uint32_t)(s.sampled_ms - zs.last_ms) >= 2U * ARM_Z_SEEK_SAMPLE_MS)
        zs.count = 0U;
    zs.sample = s.sample;
    zs.last_ms = s.sampled_ms;
    switch (zs.detail) {
    case Z_PRECHECK:
        zs.pos_start = zs.peak = s.position;
        a->flags |= ARM_FLAG_MOVING;
        z_enter(Z_SEEK, now_ms, motor_bus_x42s_set_velocity_clim(ARM_Z_MOTOR_ADDR,
            g_cfg[ARM_AXIS_Z].home_dir_sign * g_cfg[ARM_AXIS_Z].dir_sign * ARM_Z_SEEK_RPM,
            ARM_Z_SEEK_ACCEL_RPM_S, ARM_Z_SEEK_MAX_MA, 0U));
        break;
    case Z_SEEK:
        z_contact(&s, now_ms);
        break;
    case Z_BRAKE:
        z_brake(&s, now_ms);
        break;
    case Z_RETURN:
        if ((s.flags & 2U) && s.rpm_abs_x10 <= 5U &&
            fabsf(z_distance(s.position, zs.pos_backoff)) <= 0.25f) {
            if (++zs.count >= 2U) {
                motor_bus_x42s_invalidate_position(ARM_Z_MOTOR_ADDR);
                z_enter(Z_ZERO, now_ms, motor_bus_x42s_clear_position(ARM_Z_MOTOR_ADDR));
            }
        } else zs.count = 0U;
        break;
    case Z_ZERO:
        if (s.position >= -ARM_ZERO_TOL_TENTHS && s.position <= ARM_ZERO_TOL_TENTHS &&
            s.rpm_abs_x10 <= 5U) {
            if (motor_bus_z_end(0U) != HAL_OK) { z_fault(Z_ABORTED); return; }
            a->pos_tenths = s.position;
            a->zero_raw = s.position - arm_mm_to_tenths(ARM_AXIS_Z, g_max_mm[ARM_AXIS_Z]);
            a->pos_mm = a->target_mm = g_max_mm[ARM_AXIS_Z];
            a->homed=1U;
            a->flags |= ARM_FLAG_HOMED;
            a->flags &= (uint8_t)~(ARM_FLAG_MOVING | ARM_FLAG_ARRIVED);
            a->next_pos_ms = now_ms;
            a->state = ARM_STATE_READY;
            zs.active = 0U;
            zs.detail = Z_DONE;
        }
        break;
    default: z_fault(Z_ACK_ERROR); break;
    }
}

/* A command being queued is not evidence that a drive executed it. */
static void home_fail(uint8_t i,uint8_t detail)
{
    arm_axis_rt_t *a=&g[i];
    a->home_detail=detail;
    a->homed=a->flags=0;
    a->state=ARM_STATE_FAULT;
    a->fault=ARM_FAULT_MOTOR;
    if(i==0) motor_bus_z_hold();
    else {
        motor_bus_arm_cancel(g_cfg[i].addr,1);
        if(i==1) (void)motor_bus_x42s_abort_homing(ARM_X_MOTOR_ADDR);
    }
}

/* One deadline for the entire power-on sequence. A transient NACK must
 * not appear as a latched axis fault in ROBOT_STATE during the retry. */
static void init_retry(arm_axis_rt_t *a,uint32_t now,uint8_t detail)
{
    a->init_retry_detail=detail;
    a->stage_ms=now;
    a->init_stage=5;
}

void arm_init_poll(uint8_t i,uint32_t now)
{
    arm_axis_rt_t *a=&g[i];
    uint8_t addr=g_cfg[i].addr,f;
    uint32_t age,ack;
    if(!a->init_stage) a->deadline_ms=now+2500U;
    else if((int32_t)(now-a->deadline_ms)>0) {
        home_fail(i,a->init_retry_detail ? a->init_retry_detail :
                    a->init_stage==1 || a->init_stage==2 ? 0x81 :
                    a->init_stage==3 ? 0x83 : Z_NO_FEEDBACK);
        return;
    } else if(a->init_stage==5) {
        if(now-a->stage_ms<100U) return;
        a->init_stage=0;
    } else if(now-a->stage_ms>350U) {
        init_retry(a,now,a->init_stage==1 || a->init_stage==2 ? 0x81 :
                         a->init_stage==3 ? 0x83 : Z_NO_FEEDBACK);
        return;
    }
    switch(a->init_stage) {
    case 0:
        motor_bus_arm_clear(addr);
        a->ack_generation=motor_bus_init_ack(addr,0);
        if(motor_bus_x42s_clear_protection(addr)!=HAL_OK) { init_retry(a,now,0x81); break; }
        a->init_stage=1; a->stage_ms=now;
        break;
    case 1:
        ack=motor_bus_init_ack(addr,0);
        if(ack==a->ack_generation) break;
        if((ack&3)!=1) { init_retry(a,now,0x81); break; }
        a->ack_generation=motor_bus_init_ack(addr,4);
        if(motor_bus_x42s_set_mode(addr,MOTOR_BUS_X42S_CTRL_MODE,0)!=HAL_OK) { init_retry(a,now,0x81); break; }
        a->init_stage=2; a->stage_ms=now;
        break;
    case 2:
        ack=motor_bus_init_ack(addr,4);
        if(ack==a->ack_generation) break;
        if((ack&3)!=1) { init_retry(a,now,0x81); break; }
        a->ack_generation=motor_bus_init_ack(addr,1);
        if(motor_bus_x42s_enable(addr,1,0)!=HAL_OK) { init_retry(a,now,0x83); break; }
        a->init_stage=3; a->stage_ms=now;
        break;
    case 3:
        ack=motor_bus_init_ack(addr,1);
        if(ack==a->ack_generation) break;
        if((ack&3)!=1) { init_retry(a,now,0x83); break; }
        motor_bus_x42s_invalidate_status(addr);
        a->init_stage=4; a->stage_ms=now;
        break;
    case 4:
        if(!motor_bus_x42s_get_status_flags(addr,&f,&age) || age>100) {
            (void)motor_bus_x42s_request_status(addr);
            break;
        }
        if((f&9U)!=1U) {
            init_retry(a,now,(f&8U)?((f&1U)?Z_PROTECTED:Z_TRIP_DISABLED):Z_DISABLED);
            break;
        }
        a->state=ARM_STATE_READY;
        a->flags=ARM_FLAG_MOTOR_OK;
        a->init_stage=a->init_retry_detail=a->home_detail=a->fault=0;
        a->next_pos_ms=now;
        motor_bus_x42s_invalidate_position(addr);
        if(i==ARM_AXIS_R) arm_r_request_drive_tune();
        break;
    default: home_fail(i,0x81); break;
    }
}

void arm_home_abort(uint8_t axis)
{
    if(!axis && zs.active) z_fault(Z_ABORTED);
    else home_fail(axis,Z_ABORTED);
}

void arm_begin_home(uint8_t i,uint8_t manual,uint32_t now)
{
    arm_axis_rt_t *a=&g[i];
    arm_reset_direction(i);
    a->homed=a->home_detail=a->fault=a->init_retry_detail=0;
    a->flags=ARM_FLAG_MOTOR_OK;
    a->state=ARM_STATE_HOMING;
    if(!i && !manual) { z_begin(); return; }
    a->stage_ms=now;
    a->deadline_ms=now+ARM_X_HOME_COLLISION_TIMEOUT_MS+2500U;
    if(i==2 || manual) {
        /* Set a soft reference only from a post-request encoder sample. */
        motor_bus_x42s_invalidate_position(g_cfg[i].addr);
        a->homing_stage=5;
        return;
    }
    a->flags|=ARM_FLAG_MOVING;
    (void)motor_bus_x42s_request_position(ARM_X_MOTOR_ADDR);
    a->ack_generation=motor_bus_init_ack(ARM_X_MOTOR_ADDR,0);
    if(motor_bus_x42s_clear_protection(ARM_X_MOTOR_ADDR)!=HAL_OK) home_fail(i,0x81);
    else a->homing_stage=1;
}

void arm_home_poll(uint8_t i,uint32_t now)
{
    arm_axis_rt_t *a=&g[i];
    if(!i && zs.active) { z_poll(); return; }
    uint8_t addr=g_cfg[i].addr,flags;
    int32_t pos;
    uint32_t ack,age;
    if((int32_t)(now-a->deadline_ms)>=0 ||
       (a->homing_stage!=3 && now-a->stage_ms>1800)) { home_fail(i,Z_TIMEOUT); return; }
    switch(a->homing_stage) {
    case 1:
        ack=motor_bus_init_ack(addr,0);
        if(ack==a->ack_generation) break;
        if((ack&3)!=1) {
            if(++a->init_retry_detail<=2U &&
               motor_bus_x42s_clear_protection(addr)==HAL_OK) {
                a->ack_generation=ack; a->stage_ms=now; break;
            }
            home_fail(i,0x84); break;
        }
        a->init_retry_detail=0U;
        a->ack_generation=motor_bus_init_ack(addr,2);
        if(motor_bus_x42s_set_homing_params(addr,0,2,1,ARM_X_HOME_COLLISION_RPM,
           ARM_X_HOME_COLLISION_TIMEOUT_MS,ARM_X_HOME_COLLISION_SL_RPM,ARM_X_HOME_COLLISION_SL_MA,
           ARM_X_HOME_COLLISION_SL_MS,0)!=HAL_OK) { home_fail(i,0x84); break; }
        a->stage_ms=now;
        a->homing_stage=2;
        break;
    case 2:
        ack=motor_bus_init_ack(addr,2);
        if(ack==a->ack_generation) break;
        if((ack&3)!=1) {
            if(++a->init_retry_detail<=2U &&
               motor_bus_x42s_set_homing_params(addr,0,2,1,ARM_X_HOME_COLLISION_RPM,
               ARM_X_HOME_COLLISION_TIMEOUT_MS,ARM_X_HOME_COLLISION_SL_RPM,ARM_X_HOME_COLLISION_SL_MA,
               ARM_X_HOME_COLLISION_SL_MS,0)==HAL_OK) {
                a->ack_generation=ack; a->stage_ms=now; break;
            }
            home_fail(i,0x85); break;
        }
        a->init_retry_detail=0U;
        a->col_origin_valid=motor_bus_x42s_get_position(addr,&a->col_origin,&age) && age<=250;
        a->ack_generation=motor_bus_init_ack(addr,3);
        if(motor_bus_x42s_start_homing(addr,2,0)!=HAL_OK) { home_fail(i,0x85); break; }
        a->col_seen_busy=0; a->stage_ms=now;
        a->col_poll_ms=now+20U;
        a->homing_stage=3;
        break;
    case 3:
        ack=motor_bus_init_ack(addr,3);
        if(ack==a->ack_generation) break;
        if((ack&3)!=1) { home_fail(i,0x85); break; }
        if((int32_t)(now-a->col_poll_ms)>=0) {
            if(a->col_poll_ms==a->stage_ms+20U) motor_bus_x42s_invalidate_homing_status(addr);
            else (void)motor_bus_x42s_request_homing_status(addr);
            a->col_poll_ms=now+(a->col_seen_busy?40U:10U);
        }
        if(!motor_bus_x42s_get_homing_status(addr,&flags,&age) ||
           (int32_t)(now-age-a->stage_ms)<20 || age>80U) break;
        if(flags&8U) { home_fail(i,0x86); break; }
        if(flags&4U) { a->col_seen_busy=1; break; }
        if(!a->col_seen_busy) {
            /* A 3B idle sample alone proves nothing. Require a fresh change
             * of position or a post-start enabled/arrived 3A, never use a
             * calibration bit in 3B as an arrival indication. */
            uint8_t moved=a->col_origin_valid && motor_bus_x42s_get_position(addr,&pos,&age) &&
                age<=60U && (int32_t)(now-age-a->stage_ms)>=20 && pos!=a->col_origin;
            uint8_t fresh=motor_bus_x42s_get_status_flags(addr,&flags,&age) &&
                age<=60U && (int32_t)(now-age-a->stage_ms)>=20;
            if(fresh && (flags&9U)!=1U) { home_fail(i,0x86); break; }
            if(!moved && !(fresh && (flags&2U))) {
                (void)motor_bus_x42s_request_position(addr);
                (void)motor_bus_x42s_request_status(addr);
                break;
            }
        }
        a->homing_stage=4; a->stage_ms=now;
        break;
    case 4:
        if(now-a->stage_ms<200) break;
        if(!motor_bus_x42s_get_position(addr,&pos,&age) || age>60) {
            (void)motor_bus_x42s_request_position(addr);
            break;
        }
        a->pos_tenths=pos;
        if(motor_bus_x42s_set_position(addr,arm_mm_to_tenths(i,ARM_X_ZERO_OFFSET_MM),
                                   5,240,240,0,0)!=HAL_OK) { home_fail(i,Z_ACK_ERROR); break; }
        motor_bus_x42s_invalidate_position(addr);
        motor_bus_x42s_invalidate_status(addr);
        a->stage_ms=now; a->homing_stage=6;
        break;
    case 6:
        if(now-a->stage_ms<400) break;
        if(!motor_bus_x42s_get_position(addr,&pos,&age) || age>60 ||
           fabsf((float)((int64_t)pos-a->pos_tenths)-arm_mm_to_tenths(i,ARM_X_ZERO_OFFSET_MM))>22 ||
           !motor_bus_x42s_get_status_flags(addr,&flags,&age) || age>60 || (flags&11)!=3) {
            (void)motor_bus_x42s_request_position(addr);
            (void)motor_bus_x42s_request_status(addr);
            break;
        }
        a->homing_stage=5;
        break;
    case 5:
        if(!motor_bus_x42s_get_position(addr,&pos,&age) || age>60) {
            (void)motor_bus_x42s_request_position(addr);
            break;
        }
        a->homed=1; a->flags=ARM_FLAG_HOMED|ARM_FLAG_MOTOR_OK;
        a->zero_raw=a->pos_tenths=pos;
        a->pos_mm=a->target_mm=0;
        a->state=ARM_STATE_READY;
        a->next_pos_ms=now;
        break;
    default: home_fail(i,0x81); break;
    }
}
