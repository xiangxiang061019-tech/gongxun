#include "arm_internal.h"
#include "FreeRTOS.h"
#include "task.h"

int32_t arm_mm_to_tenths(uint8_t axis, float mm)
{
    float v = mm * ARM_TENTHS_PER_REV / g_mpr[axis];
    v *= (float)g_cfg[axis].dir_sign;
    return (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

float arm_tenths_to_mm(uint8_t axis, int32_t tenths)
{
    return (float)tenths / ARM_TENTHS_PER_REV * g_mpr[axis] *
           (float)g_cfg[axis].dir_sign;
}
/* Both configuration fields are in hundredths of a mm. Compare the
 * signed encoder displacement by cross-multiplication. A rounded mm
 * reading can otherwise round a sub-threshold count UP to the floor,
 * or round a count that is exactly on the floor DOWN. */
uint8_t z_encoder_at_height(int32_t ticks,int32_t floor_cmm)
{
    const int64_t z = (int64_t)ticks - g[ARM_AXIS_Z].zero_raw;
    if (z < INT32_MIN || z > INT32_MAX) return 0U;
    const int32_t pitch_cmm = (int32_t)roundf(g_mpr[ARM_AXIS_Z] * 100.f);
    return pitch_cmm > 0 && z * g_cfg[ARM_AXIS_Z].dir_sign * pitch_cmm >=
                            (int64_t)floor_cmm * (int32_t)ARM_TENTHS_PER_REV;
}

uint8_t z_encoder_at_rotation_height(int32_t ticks)
{
    return z_encoder_at_height(ticks,(int32_t)roundf(g_r_safe_z_mm*100.f));
}

uint8_t z_floor_reachable(int32_t floor_cmm)
{
    int32_t pitch=(int32_t)roundf(g_mpr[ARM_AXIS_Z]*100.f);
    int64_t top=(int64_t)roundf(g_max_mm[ARM_AXIS_Z]*100.f)*3600;
    return pitch>0 && (top/pitch)*pitch>=(int64_t)floor_cmm*3600;
}

/* Never borrow the FD arrival or linear travel tolerances. The cached
 * count must pass independently. Accept a lower floating display only
 * when it exactly reproduces that same, already verified encoder count. */
uint8_t arm_z_safe_for_rotate(void)
{
    const arm_axis_rt_t *z = &g[ARM_AXIS_Z];
    if (!z->homed || z->state==ARM_STATE_FAULT || z->state==ARM_STATE_OFFLINE ||
        z->state==ARM_STATE_HOMING || !(z->target_mm >= g_r_safe_z_mm) ||
        !z_encoder_at_rotation_height(z->pos_tenths)) return 0U;
    return z->pos_mm >= g_r_safe_z_mm ||
           z->pos_mm == arm_tenths_to_mm(ARM_AXIS_Z,z->pos_tenths - z->zero_raw);
}

uint8_t arm_can_start_r(void)
{
    int32_t ticks;
    uint32_t age;
    if (!arm_z_safe_for_rotate()) return 0U;
    /* Reject a new low reading even before the READY cache refresh.
     * An absent/stale sample cannot drive the motor: profile_move()
     * waits for one before transmission. */
    if (motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR, &ticks, &age) && age <= 400U)
        return z_encoder_at_rotation_height(ticks);
    return 1U;
}

/* Use the physical encoder AND the target. The bus owns the electrical
 * stop path. A retraction is always allowed to reduce exposure. */
static uint8_t x_inside(void)
{
    const arm_axis_rt_t *x=&g[ARM_AXIS_X];
    if (!x->homed || x->pos_mm>5.f || x->state==ARM_STATE_FAULT ||
        x->state==ARM_STATE_OFFLINE || x->state==ARM_STATE_HOMING ||
        (x->state==ARM_STATE_MOVING && (x->target_mm>5.f ||
         !arm_x_travel_goal(x->command_c,x->command_c+x->trim_c)))) return 0;
    int32_t raw;
    uint32_t age;
    if(!motor_bus_x42s_get_position(ARM_X_MOTOR_ADDR,&raw,&age)) {
        const arm_profile_t *p=&profiles[ARM_AXIS_X];
        (void)motor_bus_x42s_request_position(ARM_X_MOTOR_ADDR);
        /* FD poll-start explicitly purges the pre-command cache. Only
         * bridge that purge for a checked in-envelope target. A matching
         * new reply always wins, including the first count above 5 mm. */
        if(x->state!=ARM_STATE_MOVING || p->phase!=FD_WAIT || !p->has_start ||
           HAL_GetTick()-p->verified_ms>=ARM_FEED_TIMEOUT_MS) return 0;
        raw=p->verified;
    } else if(age>500U) {
        (void)motor_bus_x42s_request_position(ARM_X_MOTOR_ADDR);
        return 0;
    }
    int64_t d=((int64_t)raw-x->zero_raw)*g_cfg[ARM_AXIS_X].dir_sign;
    return d*(int32_t)roundf(g_mpr[ARM_AXIS_X]*100.f)<=500LL*3600;
}

static arm_cmd_t mail[3];
static volatile uint8_t pending,reserved,consuming_stop;
/* Schema 514 carries the taught Z/R pair in WAIT_TRAY. Retain it across
 * operations, including STOP. The host also checks the saved geometry. */
static struct { int32_t z_cmm,r_cdeg; uint8_t valid; } tray_landing;
static uint32_t travel_x_query;
static volatile uint8_t refresh_wheels;

/* Telemetry hint only. The encoder-based travel interlock is independent. */
uint8_t arm_refresh_wheels(void) { return refresh_wheels; }

void arm_travel_x_feedback(int32_t raw)
{
    /* The bus owner can revoke unsent preloads on the matching 0x36
     * reply. Do not wait for the next ArmTask or ChassisTask release. */
    int64_t d=((int64_t)raw-g[ARM_AXIS_X].zero_raw)*g_cfg[ARM_AXIS_X].dir_sign;
    if(d*(int32_t)roundf(g_mpr[ARM_AXIS_X]*100.f)>500LL*3600 &&
       (chassis_has_command() || motor_bus_chassis_moving())) chassis_post_stop();
}

uint8_t arm_travel_active(void)
{
    /* Include the entire interval between acceptance of RUN and the
     * first nonzero vector, as well as the four-wheel coast witness. */
    return chassis_has_command() || motor_bus_chassis_moving() || motor_bus_chassis_settling();
}

static uint8_t travel_height(void)
{
    int32_t raw;
    uint32_t age;
    if(!arm_z_safe_for_rotate()) return 0;
    if(motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR,&raw,&age))
        return age<=500U && z_encoder_at_rotation_height(raw);
    /* FD purges its arrival cache. Only the same verified pre-FD sample
     * may bridge that gap, and never for more than a feed lease. */
    return profiles[0].phase==FD_WAIT && profiles[0].has_start &&
        HAL_GetTick()-profiles[0].verified_ms<ARM_FEED_TIMEOUT_MS &&
        z_encoder_at_rotation_height(profiles[0].verified);
}

static uint8_t x_pending_inside(int32_t command)
{
    int32_t physical;
    return arm_preview_goal(ARM_AXIS_X,command,&physical) && arm_x_travel_goal(command,physical);
}

uint8_t arm_chassis_permitted(void)
{
    const int32_t floor=(int32_t)roundf(g_r_safe_z_mm*100.f);
    if((g[0].state!=ARM_STATE_READY && g[0].state!=ARM_STATE_MOVING) || (lift.active &&
       (!arm_x_travel_goal(lift.cmd.target[1],lift.x_goal_c) ||
        lift.cmd.target[0]<floor || lift.cmd.z_cruise_cmm<floor))) return 0;
    /* An ARCH owns all three bits but only mail[0]. Never interpret
     * unrelated old single-axis mail while the group is pending. */
    for(unsigned a=0;a<3;a++) if(reserved&(1U<<a)) {
        const arm_cmd_t *c=mail+a;
        if(!a && c->cmd==ARM_ARCH) {
            if(c->target[0]<floor || c->cruise<floor || !x_pending_inside(c->target[1])) return 0;
            break;
        }
        if(c->cmd!=ARM_SINGLE || (!a && c->target[0]<floor) ||
           (a==ARM_AXIS_X && !x_pending_inside(c->target[1]))) return 0;
    }
    /* Applies to initial and continuing manual/debug/trajectory commands.
     * A stationary, low wrist must not authorize the first wheel frame. */
    return travel_height() && x_inside();
}

uint8_t arm_wire_tray_permitted(void)
{
    if(arm_any_stop_pending() || g[0].state!=ARM_STATE_READY ||
       !travel_height() || (!lift.active && arm_is_busy())) return 0U;
    int32_t z,r;
    uint32_t age;
    if(!motor_bus_x42s_get_position(ARM_Z_MOTOR_ADDR,&z,&age) || age>250U) return 0U;
    /* Before the first landing the board has no taught sector. Only
     * allow a retracted wrist or the top stop for manual calibration. */
    if(!tray_landing.valid)
        return x_inside() || z_encoder_at_height(z,(int32_t)lroundf(g_max_mm[0]*100.f)-1);
    if(z_encoder_at_height(z,tray_landing.z_cmm+1000)) return 1U;
    if(!g[2].homed || g[2].state!=ARM_STATE_READY ||
       !motor_bus_x42s_get_position(ARM_R_MOTOR_ADDR,&r,&age) || age>250U) return 0U;
    int64_t angle=((int64_t)r-g[2].zero_raw)*g_cfg[2].dir_sign*
                  (int32_t)lroundf(g_mpr[2]*100.f);
    int64_t delta=(angle-3600LL*tray_landing.r_cdeg)%(3600LL*36000);
    if(delta>3600LL*18000) delta-=3600LL*36000;
    if(delta< -3600LL*18000) delta+=3600LL*36000;
    int64_t sector=3600LL*(1800+(int32_t)lroundf(g_r_backlash_deg*100.f));
    return delta>sector || delta< -sector;
}

uint8_t envelope_ok(uint8_t axis,float target)
{
    if (!arm_travel_active()) return 1U;
    if ((axis==ARM_AXIS_X && target>5.f) || (axis==ARM_AXIS_Z && target<g_r_safe_z_mm))
        return 0;
    /* Loaded and unloaded transfers both require the safe rotation floor. */
    return x_inside() && travel_height();
}
const arm_axis_cfg_t g_cfg[3]={
    {ARM_Z_MOTOR_ADDR,ARM_Z_DIR_SIGN,ARM_Z_HOMING_DIR_SIGN,ARM_Z_MIN_MM,ARM_Z_SPEED_MM_S,ARM_Z_ACCEL_MM_S2},
    {ARM_X_MOTOR_ADDR,ARM_X_DIR_SIGN,ARM_X_HOMING_DIR_SIGN,ARM_X_MIN_MM,ARM_X_SPEED_MM_S,ARM_X_ACCEL_MM_S2},
    {ARM_R_MOTOR_ADDR,ARM_R_DIR_SIGN,0,ARM_R_MIN_DEG,ARM_R_SPEED_DEG_S,ARM_R_ACCEL_DEG_S2}
};
const float g_mpr[3]={ARM_Z_MM_PER_REV,ARM_X_MM_PER_REV,ARM_R_DEG_PER_REV};
float g_r_safe_z_mm,g_max_mm[3],g_r_backlash_deg,g_x_backlash_mm;
arm_axis_rt_t g[3];
volatile uint8_t r_precision,axis_stop_pending;
static uint16_t cruise_cmm;
/* Motor #7 (R) & Motor #5 (Z) ZDT_X42S X-firmware FOC PID & stiffness (RAM-only on boot).
 * Factory defaults: pTkp=pBkp=126640, vkp=15600, vki=26, stiffness=388.
 * R (55k/15.6k/12/200) kills X=60 mm 5 Hz oscillation;
 * Z (80k/12k/18/220) kills high-frequency belt buzzing & overheating while holding gravity. */
static uint32_t r_pid_ptkp,r_pid_vkp,r_pid_vki,r_stiffness;
static uint32_t z_pid_ptkp,z_pid_vkp,z_pid_vki,z_stiffness,drive_tune_ms;
static volatile uint8_t r_tune_mask,r_tune_save,z_tune_mask,z_tune_save;

void arm_r_request_drive_tune(void)
{
    taskENTER_CRITICAL();
    r_tune_save=0U;
    r_tune_mask=3U;
    taskEXIT_CRITICAL();
}

void arm_z_request_drive_tune(void)
{
    taskENTER_CRITICAL();
    z_tune_save=0U;
    z_tune_mask=3U;
    taskEXIT_CRITICAL();
}

uint8_t arm_init(void)
{
    g_max_mm[0]=ARM_Z_MAX_MM; g_max_mm[1]=ARM_X_MAX_MM; g_max_mm[2]=ARM_R_MAX_DEG;
    g_r_safe_z_mm=ARM_R_SAFE_Z_MIN_MM;
    cruise_cmm=13800;
    refresh_wheels=0;
    tray_landing.valid=0;
    travel_x_query=HAL_GetTick();
    g_r_backlash_deg=ARM_R_BACKLASH_DEG;
    g_x_backlash_mm=0.f;
    for(uint8_t i=0;i<3;i++) arm_reset_direction(i);
    memset(g,0,sizeof(g));
    memset(profiles,0,sizeof(profiles));
    memset(axis_stream,0,sizeof(axis_stream));
    memset(&lift,0,sizeof(lift));
    r_precision=ARM_PRECISION_DROP;
    pending=reserved=axis_stop_pending=consuming_stop=0;
    r_pid_ptkp=68000U; r_pid_vkp=15600U; r_pid_vki=18U; r_stiffness=240U;
    z_pid_ptkp=126640U; z_pid_vkp=15600U; z_pid_vki=26U; z_stiffness=388U;
    r_tune_mask=0U; r_tune_save=0U; z_tune_mask=0U; z_tune_save=0U; drive_tune_ms=0U;
    return 1;
}

uint8_t arm_is_busy(void)
{
    if(reserved || lift.active || axis_stop_pending) return 1;
    for(unsigned i=0;i<3;i++)
        if(g[i].state==ARM_STATE_MOVING || g[i].state==ARM_STATE_HOMING) return 1;
    return 0;
}

static void stop_axes(uint8_t mask)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if(lift.active || ((reserved&1) && mail[0].cmd==ARM_ARCH)) mask=7;
    if(!lift.active && (mask&1) && (reserved&1) && mail[0].cmd==ARM_ARCH &&
       (mail[0].flags&ARM_ARCH_WAIT_TRAY)) servo_tray_release();
    axis_stop_pending|=mask;
    pending&=(uint8_t)~mask;
    reserved&=(uint8_t)~mask;
    __set_PRIMASK(irq);
    /* Do not wait for the next ArmTask period or a free command slot. */
    if(mask&1) { (void)motor_bus_z_cancel(); motor_bus_z_hold(); }
    for(uint8_t i=1;i<3;i++) if(mask&(1U<<i))
        motor_bus_arm_cancel(g_cfg[i].addr, i==ARM_AXIS_X && g[i].state==ARM_STATE_HOMING);
}

void arm_latch_estop(void) { stop_axes(7); }
uint8_t arm_any_stop_pending(void) { return axis_stop_pending || consuming_stop; }
uint8_t arm_stop_pending(uint8_t axis)
{
    return axis>=3 || (axis_stop_pending & (1U<<axis))!=0;
}

static uint8_t configure(const arm_cmd_t *c)
{
    int32_t value=c->target[0];
    uint8_t i=c->axis;
    if(i==1 || i==2) {
        if(i==1 && g[0].homed) return BAD_STATE;
        if(i==2 && c->target[1]) value=c->target[1];
        if(value<=0 || value>65535) return BAD_PARAM;
        uint8_t a=i-1;
        if(g[a].state==ARM_STATE_MOVING || g[a].state==ARM_STATE_HOMING ||
           (reserved&(1U<<a)) || lift.active) return BUSY;
        if(g[a].homed && g[a].pos_mm>value*.01f) return BAD_STATE;
        g_max_mm[a]=value/100.f; /* Never move an existing zero_raw. */
        return ACK_OK;
    }
    if(i==3 || i==4) {
        uint8_t rc=ACK_OK;
        taskENTER_CRITICAL();
        if(g[2].state==ARM_STATE_MOVING || g[2].state==ARM_STATE_HOMING ||
           lift.active || (reserved&7U)) rc=BUSY;
        else if(value<0 || value>(i==4 ? 1:65535)) rc=BAD_PARAM;
        else if(i==3 && arm_travel_active() &&
                (g[0].target_mm<value/100.f || !z_encoder_at_height(g[0].pos_tenths,value))) rc=BUSY;
        else if(i==4) r_precision=(uint8_t)value;
        else g_r_safe_z_mm=value/100.f;
        taskEXIT_CRITICAL();
        return rc;
    }
    if(i==5 || i==6) {
        if(value<0 || value>300) return BAD_PARAM;
        uint8_t rc=ACK_OK;
        taskENTER_CRITICAL();
        if(lift.active || (reserved&7U) || arm_any_stop_pending() || arm_is_busy()) rc=BUSY;
        else if(i==5) { g_r_backlash_deg=value/100.f; arm_reset_direction(ARM_AXIS_R); }
        else { g_x_backlash_mm=value/100.f; arm_reset_direction(ARM_AXIS_X); }
        taskEXIT_CRITICAL();
        return rc;
    }
    if(i==7 || i==8) {
        uint8_t rc=ACK_OK;
        taskENTER_CRITICAL();
        if(g[2].state==ARM_STATE_MOVING || g[2].state==ARM_STATE_HOMING ||
           lift.active || (reserved&7U) || arm_any_stop_pending()) rc=BUSY;
        else if(i==7) {
            if(c->target[0]<5000 || c->target[0]>200000 ||
               c->target[1]<1000 || c->target[1]>50000 ||
               c->target[2]<0 || c->target[2]>200) rc=BAD_PARAM;
            else {
                r_pid_ptkp=(uint32_t)c->target[0];
                r_pid_vkp=(uint32_t)c->target[1];
                r_pid_vki=(uint32_t)c->target[2];
                r_tune_save=(uint8_t)(c->flags & 1U);
                r_tune_mask|=1U;
            }
        } else {
            if(c->target[0]<50 || c->target[0]>600) rc=BAD_PARAM;
            else {
                r_stiffness=(uint32_t)c->target[0];
                r_tune_save=(uint8_t)(c->flags & 1U);
                r_tune_mask|=2U;
            }
        }
        taskEXIT_CRITICAL();
        return rc;
    }
    if(i==9 || i==10) {
        uint8_t rc=ACK_OK;
        taskENTER_CRITICAL();
        if(g[0].state==ARM_STATE_MOVING || g[0].state==ARM_STATE_HOMING ||
           lift.active || (reserved&7U) || arm_any_stop_pending()) rc=BUSY;
        else if(i==9) {
            if(c->target[0]<10000 || c->target[0]>200000 ||
               c->target[1]<2000 || c->target[1]>40000 ||
               c->target[2]<0 || c->target[2]>150) rc=BAD_PARAM;
            else {
                z_pid_ptkp=(uint32_t)c->target[0];
                z_pid_vkp=(uint32_t)c->target[1];
                z_pid_vki=(uint32_t)c->target[2];
                z_tune_save=(uint8_t)(c->flags & 1U);
                z_tune_mask|=1U;
            }
        } else {
            if(c->target[0]<80 || c->target[0]>600) rc=BAD_PARAM;
            else {
                z_stiffness=(uint32_t)c->target[0];
                z_tune_save=(uint8_t)(c->flags & 1U);
                z_tune_mask|=2U;
            }
        }
        taskEXIT_CRITICAL();
        return rc;
    }
    return BAD_PARAM;
}

static uint8_t validate_move(const arm_cmd_t *c,uint8_t i)
{
    if(!g[i].homed) return UNHOMED;
    if(g[i].state!=ARM_STATE_READY) return g[i].state==ARM_STATE_MOVING ? BUSY:BAD_STATE;
    uint8_t traveling=arm_travel_active();
    if(traveling) {
        if(i==ARM_AXIS_Z && c->target[i]<lroundf(g_r_safe_z_mm*100.f)) return Z_LOW;
        if(i==ARM_AXIS_X && c->target[i]>500) return BUSY;
    }
    float target=c->target[i]/100.f;
    if(target<g_cfg[i].min_mm || target>g_max_mm[i] ||
       (c->rate[i][0] && c->rate[i][0]*60.f<g_mpr[i]) ||
       (c->rate[i][1] && c->rate[i][1]*60.f<g_mpr[i])) return BAD_PARAM;
    int32_t physical;
    if(!arm_preview_goal(i,c->target[i],&physical)) return BAD_PARAM;
    if(traveling && i==ARM_AXIS_X && !arm_x_travel_goal(c->target[i],physical)) return BUSY;
    if(!envelope_ok(i,physical/100.f)) return BUSY;
    if(c->cmd==ARM_SINGLE && ((i==2 && !arm_can_start_r()) ||
       (i==0 && (g[2].state==ARM_STATE_MOVING || (reserved&4)) && target<g_r_safe_z_mm)))
        return Z_LOW;
    return ACK_OK;
}

uint8_t arm_dispatch(const arm_cmd_t *c)
{
    if(c->cmd==ARM_STOP) {
        if(c->axis>2 && c->axis!=255) return BAD_PARAM;
        stop_axes(c->axis==255?7:(uint8_t)(1U<<c->axis));
        /* Invalid extensions never suppress the emergency FE request. */
        return (c->flags&~31U) ? BAD_PARAM:ACK_OK;
    }
    if(!c->cmd || c->cmd>ARM_CONFIG || c->res || c->res2 || (c->flags&~31U)) return BAD_PARAM;
    if(c->cmd==ARM_CONFIG) return configure(c);
    if(safety_is_estop()) return BAD_STATE;
    uint8_t arch=c->cmd==ARM_ARCH;
    if(!arch && c->axis>2) return BAD_PARAM;
    uint8_t axis=arch?0:c->axis,mask=arch?7:(uint8_t)(1U<<axis);
    if(lift.active || ((reserved|axis_stop_pending)&mask)) return BUSY;
    for(uint8_t i=0;i<3;i++) if(mask&(1U<<i)) {
        if(arch || c->cmd==ARM_SINGLE) {
            uint8_t rc=validate_move(c,i);
            if(rc) return rc;
        } else {
            if(g[i].state==ARM_STATE_MOVING || g[i].state==ARM_STATE_HOMING) return BUSY;
            if(c->cmd!=ARM_CLEAR && g[i].state!=ARM_STATE_READY) return BAD_STATE;
            if(c->cmd!=ARM_CLEAR && arm_travel_active()) return BUSY;
            if(i==0 && (g[2].state==ARM_STATE_MOVING || (reserved&4))) return BUSY;
        }
    }
    if(arch) {
        if(c->margin<1000 || c->cruise<c->gate || c->cruise>lroundf(g_max_mm[0]*100.f) ||
           (c->target[0]<c->cruise && c->target[0]+c->margin>c->cruise) || c->tray_pos>4095)
            return BAD_PARAM;
        if(c->cruise<lroundf(g_r_safe_z_mm*100.f) || !z_floor_reachable(c->cruise)) return Z_LOW;
    }
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(safety_is_estop() || (axis_stop_pending&mask)) { __set_PRIMASK(key); return BAD_STATE; }
    if(arch && (c->flags&ARM_ARCH_WAIT_TRAY) && !servo_tray_claim(c->tray_pos)) {
        __set_PRIMASK(key);
        return BUSY;
    }
    mail[axis]=*c;
    reserved|=mask;
    pending|=(uint8_t)(1U<<axis);
    __set_PRIMASK(key);
    return ACK_OK;
}

void arm_begin_move(uint8_t i,int32_t dest,uint16_t speed,uint16_t accel,uint8_t flags)
{
    arm_axis_rt_t *a=&g[i];
    int32_t physical;
    if(!arm_preview_goal(i,dest,&physical)) { profile_fault(i,ARM_FAULT_LIMIT); return; }
    float target=physical/100.f;
    if(a->state!=ARM_STATE_READY || !a->homed || target<g_cfg[i].min_mm ||
       target>g_max_mm[i] || (i==2 && !arm_can_start_r()) ||
       (i==0 && g[2].state==ARM_STATE_MOVING && target<g_r_safe_z_mm) ||
       (i==ARM_AXIS_X && arm_travel_active() && !arm_x_travel_goal(dest,physical)) ||
       !envelope_ok(i,target) || safety_is_estop() || (axis_stop_pending&(1U<<i))) {
        profile_fault(i,ARM_FAULT_ABORTED);
        return;
    }
    a->short_drop=(!i && (flags&ARM_SHORT_DROP)) ? (speed ? 1U:2U) : 0U;
    a->move_speed_mm_s=speed?speed/10.f:g_cfg[i].speed_mm_s;
    a->move_accel_mm_s2=accel?accel:g_cfg[i].accel_mm_s2;
    a->command_c=dest;
    a->trim_c=physical-dest;
    a->target_mm=target;
    a->fault=a->profile_fault_detail=a->home_detail=0;
    a->flags=(a->flags&~ARM_FLAG_ARRIVED)|ARM_FLAG_MOVING;
    a->state=ARM_STATE_MOVING;
}

static void consume(uint8_t i,const arm_cmd_t *c,uint32_t now)
{
    arm_axis_rt_t *a=&g[i];
    switch(c->cmd) {
    case ARM_SINGLE: arm_begin_move(i,c->target[i],c->rate[i][0],c->rate[i][1],c->flags); break;
    case ARM_ARCH: {
        arm_lift_cmd_t l={.flags=c->flags,.z_gate_cmm=c->gate,.z_cruise_cmm=c->cruise,
          .z_drop_r_window_cdeg=c->r_win,.z_drop_x_window_cmm=c->x_win,
          .z_vertical_margin_cmm=c->margin,.tray_pos=c->tray_pos,.tray_speed=c->tray_spd};
        for(unsigned j=0;j<3;j++) {
            l.target[j]=c->target[j]; l.speed[j]=c->rate[j][0]; l.accel[j]=c->rate[j][1];
        }
        cruise_cmm=c->cruise;
        if(c->flags&ARM_ARCH_WAIT_TRAY) {
            tray_landing.z_cmm=c->target[0];
            tray_landing.r_cdeg=c->target[2];
            tray_landing.valid=1U;
        }
        start_lift(&l,now);
        break;
    }
    case ARM_HOME: case ARM_SET_ZERO:
        if(!arm_travel_active()) arm_begin_home(i,c->cmd==ARM_SET_ZERO,now);
        else profile_fault(i,ARM_FAULT_ABORTED);
        break;
    case ARM_CLEAR:
        arm_reset_direction(i);
        *a=(arm_axis_rt_t){.state=ARM_STATE_INIT};
        break;
    default: break;
    }
}

void arm_poll(uint32_t now)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    uint8_t stop=axis_stop_pending;
    consuming_stop=stop;
    axis_stop_pending=0;
    __set_PRIMASK(key);
    if(stop && lift.active) {
        motor_bus_arch_schedule(0);
        if(lift.cmd.flags&ARM_ARCH_WAIT_TRAY) servo_tray_release();
        lift.active=0;
        stop=7;
    }
    for(uint8_t i=0;i<3;i++) if(stop&(1U<<i)) {
        if(g[i].state==ARM_STATE_HOMING) arm_home_abort(i);
        else if(g[i].state==ARM_STATE_MOVING) {
            arm_issue_stop(i);
            g[i].flags&=(uint8_t)~(ARM_FLAG_MOVING|ARM_FLAG_ARRIVED);
            g[i].state=ARM_STATE_READY;
            g[i].target_mm=g[i].pos_mm;
            if(safety_is_estop()) { g[i].state=ARM_STATE_FAULT; g[i].fault=ARM_FAULT_ABORTED; }
        }
    }
    consuming_stop=0;
    if(safety_is_estop()) return;
    /* Classify an unsafe held height before a horizontal axis can cancel
     * the group. Retain the Z witness and subcode in ROBOT_STATE. */
    if(lift.active && (!arm_tray_interlock_ok() ||
       (g[0].state==ARM_STATE_READY && lift.arch_phase>=ARCH_CRUISE)))
        arch_tick(now);
    for(uint8_t i=0;i<3;i++) {
        key=__get_PRIMASK();
        __disable_irq();
        uint8_t bit=(uint8_t)(1U<<i),work=pending&bit;
        arm_cmd_t c=mail[i];
        pending&=(uint8_t)~bit;
        __set_PRIMASK(key);
        if(work) {
            if(!(axis_stop_pending&bit) && !safety_is_estop()) consume(i,&c,now);
            key=__get_PRIMASK();
            __disable_irq();
            reserved&=(uint8_t)~(c.cmd==ARM_ARCH?7:bit);
            __set_PRIMASK(key);
        }
        arm_axis_rt_t *a=&g[i];
        if(safety_is_estop()) return;
        if(a->state==ARM_STATE_INIT) arm_init_poll(i,now);
        else if(a->state==ARM_STATE_HOMING) arm_home_poll(i,now);
        else if(a->state==ARM_STATE_MOVING) profile_move(i,now);
        else if(a->state==ARM_STATE_READY) {
            int32_t raw;
            uint32_t age;
            if(motor_bus_x42s_get_position(g_cfg[i].addr,&raw,&age) && age<=250) {
                int64_t ticks=(int64_t)raw-a->zero_raw;
                if(ticks>INT32_MAX || ticks<INT32_MIN) { profile_fault(i,ARM_FAULT_LIMIT); continue; }
                a->pos_tenths=raw;
                a->pos_mm=arm_tenths_to_mm(i,(int32_t)ticks);
            }
            if(i==ARM_AXIS_X && !lift.active && arm_travel_active() &&
               (int32_t)(now-travel_x_query)>=0) {
                (void)motor_bus_x42s_request_position(ARM_X_MOTOR_ADDR);
                travel_x_query=now+20U;
            }
            if(!lift.active && (int32_t)(now-a->next_pos_ms)>=0) {
                (void)motor_bus_x42s_request_position(g_cfg[i].addr);
                (void)motor_bus_x42s_request_status(g_cfg[i].addr);
                a->next_pos_ms=now+ARM_POSITION_POLL_MS;
            }
        }
    }
    lift_gate(now);
    arch_tick(now);
    if((r_tune_mask || z_tune_mask) && !lift.active && !arm_is_busy() &&
       (int32_t)(now-drive_tune_ms)>=0) {
        uint32_t ptkp,vkp,vki,stiff;
        uint8_t mask,save;
        if(r_tune_mask && g[ARM_AXIS_R].state==ARM_STATE_READY) {
            taskENTER_CRITICAL();
            mask=r_tune_mask; save=r_tune_save;
            ptkp=r_pid_ptkp; vkp=r_pid_vkp; vki=r_pid_vki; stiff=r_stiffness;
            taskEXIT_CRITICAL();
            if(mask&1U) {
                if(motor_bus_x42s_set_pid(ARM_R_MOTOR_ADDR,save,ptkp,ptkp,vkp,vki)==HAL_OK) {
                    taskENTER_CRITICAL(); r_tune_mask&=(uint8_t)~1U; taskEXIT_CRITICAL();
                    drive_tune_ms=now+(save ? 80U : 25U);
                }
            } else if(mask&2U) {
                if(motor_bus_x42s_set_stiffness(ARM_R_MOTOR_ADDR,save,stiff)==HAL_OK) {
                    taskENTER_CRITICAL(); r_tune_mask&=(uint8_t)~2U; taskEXIT_CRITICAL();
                    drive_tune_ms=now+(save ? 80U : 25U);
                }
            }
        } else if(z_tune_mask && g[ARM_AXIS_Z].state==ARM_STATE_READY) {
            taskENTER_CRITICAL();
            mask=z_tune_mask; save=z_tune_save;
            ptkp=z_pid_ptkp; vkp=z_pid_vkp; vki=z_pid_vki; stiff=z_stiffness;
            taskEXIT_CRITICAL();
            if(mask&1U) {
                if(motor_bus_x42s_set_pid(ARM_Z_MOTOR_ADDR,save,ptkp,ptkp,vkp,vki)==HAL_OK) {
                    taskENTER_CRITICAL(); z_tune_mask&=(uint8_t)~1U; taskEXIT_CRITICAL();
                    drive_tune_ms=now+(save ? 80U : 25U);
                }
            } else if(mask&2U) {
                if(motor_bus_x42s_set_stiffness(ARM_Z_MOTOR_ADDR,save,stiff)==HAL_OK) {
                    taskENTER_CRITICAL(); z_tune_mask&=(uint8_t)~2U; taskEXIT_CRITICAL();
                    drive_tune_ms=now+(save ? 80U : 25U);
                }
            }
        }
    }
    /* Refresh all four stationary RPMs before releasing a high fold
     * to the chassis. Keep the pause during homing and station work. */
    uint8_t returning=lift.active ?
        (lift.x_goal_c<=500 && lift.cmd.target[0]>=lroundf(g_r_safe_z_mm*100.f)) :
        (g[1].target_mm<=5.f && g[0].target_mm>=g_r_safe_z_mm);
    for(unsigned i=0;i<3;i++)
        if(!g[i].homed || (g[i].state!=ARM_STATE_READY && g[i].state!=ARM_STATE_MOVING))
            returning=0;
    refresh_wheels=returning && !axis_stop_pending;
}

void arm_task(void *argument)
{
    uint32_t next=osKernelGetTickCount();
    (void)argument;
    for(;;) {
        safety_beat(SAFETY_BEAT_ARM);
        arm_poll(HAL_GetTick());
        system_wait_period(&next,10);
    }
}

void arm_snapshot(robot_state_t *state,diag_t *diag)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(state) {
        for(unsigned i=0;i<3;i++) {
            arm_axis_rt_t *a=&g[i];
            state->pos[i]=(int32_t)lroundf(a->pos_mm*100.f);
            state->stat[i]=(uint8_t)(a->state|(a->homed?16:0)|((a->flags&6U)<<4)|(a->fault?128:0));
            state->fault[i]=a->home_detail ? a->home_detail :
                (a->profile_fault_detail?(uint8_t)(0xe0U+a->profile_fault_detail):a->fault);
        }
        if(lift.active) state->sys_flags|=R1_ARCH;
        if(lift.active?lift.mode:r_precision) state->sys_flags|=R1_PREC;
        uint16_t ma;
        uint32_t age;
        if(motor_bus_arm_phase(5,&ma,&age) && age<=100) state->z_current_ma=ma;
    }
    if(diag) {
        diag->z_max_cmm=(uint16_t)lroundf(g_max_mm[0]*100.f);
        diag->x_max_cmm=(uint16_t)lroundf(g_max_mm[1]*100.f);
        diag->r_safe_z_cmm=(uint16_t)lroundf(g_r_safe_z_mm*100.f);
        diag->z_cruise_cmm=cruise_cmm;
        diag->r_backlash_cdeg=(uint16_t)lroundf(g_r_backlash_deg*100.f);
        diag->x_backlash_cmm=(uint16_t)lroundf(g_x_backlash_mm*100.f);
    }
    __set_PRIMASK(key);
}
