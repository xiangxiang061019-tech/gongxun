#include "chassis/chassis_control.h"
#include "chassis/drive.h"
#include "motor_bus/motor_bus_chassis.h"
#include "arm/arm_control.h"
#include "safety/safety_monitor.h"
#include "system/system_timing.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static drive_t drive;
static const uint8_t wheel_id[]={CHASSIS_MOTOR_ADDR_0,CHASSIS_MOTOR_ADDR_1,
    CHASSIS_MOTOR_ADDR_2,CHASSIS_MOTOR_ADDR_3};
static struct {
    vec3 twist;
    uint32_t expiry,previous;
    int16_t debug[4],rpm[4];
    uint16_t max_us,ekf_us;
    uint8_t mask;
    volatile uint8_t enabled,test,kill,editing;
} ctl;

void chassis_init(void)
{
    memset(&ctl,0,sizeof(ctl));
    drive_reset(&drive);
    motor_bus_chassis_init();
}

void chassis_post_stop(void)
{
    taskENTER_CRITICAL();
    ctl.kill=1;
    ctl.enabled=ctl.test=0;
    ctl.twist=(vec3){0};
    motor_bus_chassis_stop();
    taskEXIT_CRITICAL();
}

uint8_t chassis_has_command(void)
{
    return !ctl.kill && (ctl.test || drive.path.state==T_RUNNING ||
        (ctl.enabled && (ctl.twist.x!=0 || ctl.twist.y!=0 || ctl.twist.w!=0)));
}

uint8_t chassis_ops_stationary(uint8_t cmd)
{
    if(ctl.enabled || ctl.test || drive.path.state==T_RUNNING ||
       motor_bus_chassis_moving() || motor_bus_chassis_settling()) return 0;
    /* A lost OPS fix can freeze a pre-braking velocity indefinitely.
     * Only ZERO/SET_POSE may substitute four fresh, stopped wheels. */
    uint32_t now=HAL_GetTick();
    if((cmd==1 || cmd==2) && drive.ekf.valid && now-drive.ekf.stamp>120U) {
        if(!motor_bus_chassis_ready() || !motor_bus_chassis_stopped() ||
           motor_bus_chassis_fault() || ctl.kill) return 0;
        for(unsigned i=0;i<4;i++) {
            int16_t rpm;
            uint32_t ms;
            if(!motor_bus_x42s_get_rpm(wheel_id[i],&rpm,&ms) || now-ms>60U ||
               rpm< -10 || rpm>10) return 0;
        }
        return 1;
    }
    vec3 v=drive_speed(&drive);
    return !drive.ekf.valid || (norm(v.x,v.y)<.015f && fabsf(v.w)<.03f);
}

uint8_t chassis_stationary(void) { return chassis_ops_stationary(0); }

static uint8_t permitted(void)
{
    return !safety_is_estop() && !ops_referencing() && motor_bus_chassis_ready() &&
           !motor_bus_chassis_fault() && arm_chassis_permitted();
}

uint8_t chassis_manual(const manual_t *c,uint32_t stamp)
{
    if(c->flags&2) { safety_request_estop(0); return ACK_OK; }
    if(c->res || c->flags>1) return BAD_PARAM;
    if(!c->flags) { chassis_post_stop(); return ACK_OK; }
    if(c->ttl_ms<20 || c->ttl_ms>RK_LINK_TIMEOUT_MS || HAL_GetTick()-stamp>=c->ttl_ms ||
       c->vx_mms< -1500 || c->vx_mms>1500 || c->vy_mms< -1500 || c->vy_mms>1500 ||
       c->wz_cdps< -36000 || c->wz_cdps>36000) return BAD_PARAM;
    if(!permitted() || ctl.test || drive.path.state==T_RUNNING) return BUSY;
    taskENTER_CRITICAL();
    if(!safety_is_estop()) {
        ctl.enabled=1;
        ctl.kill=0;
        ctl.twist=(vec3){.001f*c->vx_mms,.001f*c->vy_mms,.01f*RAD*c->wz_cdps};
        ctl.expiry=stamp+c->ttl_ms;
    }
    taskEXIT_CRITICAL();
    return ACK_OK;
}

/* RkRx prepares only inactive paths. ChassisTask will never inspect a
 * partially prepared spline. No IRQ masking during integration or planning. */
uint8_t chassis_upload(const uint8_t *p,uint16_t n,unsigned port)
{
    if(ctl.enabled || ctl.test || drive.path.state==T_RUNNING) return BUSY;
    ctl.editing=1;
    __DMB();
    uint8_t rc=traj_upload(&drive.path,p,n,port);
    if(rc==ACK_OK && n==sizeof(traj_begin_t) && !p[0]) ops_mount_from_begin(&drive.path.head);
    __DMB();
    ctl.editing=0;
    return rc;
}

uint8_t chassis_action(const traj_ctrl_t *c,unsigned port,uint32_t stamp)
{
    uint8_t rc;
    if(c->action==2 || c->action==3) {
        taskENTER_CRITICAL();
        rc=traj_action(&drive.path,c,(vec3){0},stamp,port);
        if(!rc && c->action==3) chassis_post_stop();
        taskEXIT_CRITICAL();
        return rc;
    }
    if(c->action!=1 && c->action!=4) return BAD_PARAM;
    if(!permitted() || !chassis_stationary()) return BUSY;
    if(!drive.ekf.valid || HAL_GetTick()-drive.ekf.stamp>60U) return OPS_FAULT;
    taskENTER_CRITICAL();
    ctl.editing=1;
    ctl.kill=0;
    vec3 q=drive_pose(&drive);
    uint16_t epoch=drive.ekf.epoch;
    taskEXIT_CRITICAL();
    rc=traj_action(&drive.path,c,q,stamp,port);
    taskENTER_CRITICAL();
    if(!rc && (safety_is_estop() || ctl.kill || drive.ekf.epoch!=epoch)) {
        traj_halt(&drive.path,TE_ACTUATOR);
        rc=BAD_STATE;
    }
    ctl.editing=0;
    taskEXIT_CRITICAL();
    return rc;
}

uint8_t chassis_debug(const sys_cmd_t *c,uint32_t stamp)
{
    if(c->arg>=4 || c->val0< -600 || c->val0>600 || c->val1<0 || c->val1>200) return BAD_PARAM;
    if(!c->val0) { chassis_post_stop(); return ACK_OK; }
    if(!permitted() || (!ctl.test && !chassis_stationary())) return BUSY;
    taskENTER_CRITICAL();
    if(!safety_is_estop()) {
        ctl.test=1; ctl.kill=0;
        memset(ctl.debug,0,sizeof(ctl.debug));
        ctl.debug[c->arg]=(int16_t)c->val0;
        ctl.expiry=stamp+(c->val1?(uint32_t)c->val1:100U);
    }
    taskEXIT_CRITICAL();
    return ACK_OK;
}

uint8_t chassis_rls_reset(void)
{
    if(!chassis_stationary()) return BUSY;
    taskENTER_CRITICAL();
    rls_reset(&drive.rls);
    taskEXIT_CRITICAL();
    return ACK_OK;
}

static void update_peak(uint16_t *peak,uint32_t start)
{
    uint32_t us=(DWT->CYCCNT-start+179U)/180U;
    if(us>*peak) *peak=sat16(us);
}

void chassis_poll(uint32_t now)
{
    uint32_t start=DWT->CYCCNT;
    int16_t sent[4];
    uint32_t max_age=0;
    ctl.mask=0;
    motor_bus_chassis_sent(sent);
    for(unsigned i=0;i<4;i++) {
        uint32_t tick;
        uint32_t age=motor_bus_x42s_get_rpm(wheel_id[i],ctl.rpm+i,&tick)?now-tick:65535;
        if(age>max_age) max_age=age;
        if(age<=SAFETY_MOTOR_FEEDBACK_TIMEOUT_MS) ctl.mask|=16U<<i;
        else if(motor_bus_chassis_moving()) ctl.mask|=1U<<i;
    }
    uint32_t begin=DWT->CYCCNT;
    drive_inputs(&drive,sent,ctl.rpm,max_age);
    ops_sample_t s;
    while(ops_take(&s)) if(drive_sample(&drive,&s)) ops_committed(&s);
    drive_fuse(&drive,now);
    update_peak(&ctl.ekf_us,begin);
    uint32_t interval=ctl.previous ? now-ctl.previous:CHASSIS_TASK_PERIOD_MS;
    float dt=interval==10U ? .010f:clip(.001f*interval,.005f,.030f);
    ctl.previous=now;
    if(ctl.editing) { motor_bus_chassis_stop(); return; }
    uint8_t running=drive.path.state==T_RUNNING;
    if((ctl.enabled || ctl.test) && (int32_t)(now-ctl.expiry)>=0) chassis_post_stop();
    if((running || ctl.enabled || ctl.test) && (!permitted() || drive.changed)) chassis_post_stop();
    uint8_t enable=!ctl.kill && !safety_is_estop() && (running || ctl.enabled);
    drive_step(&drive,ctl.twist,enable,now,dt);
    taskENTER_CRITICAL();
    if(ctl.kill || safety_is_estop()) {
        if(drive.path.state==T_RUNNING) traj_halt(&drive.path,TE_ACTUATOR);
        drive_idle(&drive);
        motor_bus_chassis_stop();
        ctl.kill=0;
    } else if(ctl.test) motor_bus_chassis_set_velocity(ctl.debug);
    else if(drive.active) motor_bus_chassis_set_velocity(drive.output.rpm);
    else motor_bus_chassis_stop();
    taskEXIT_CRITICAL();
    update_peak(&ctl.max_us,start);
}

/* Watch-only telemetry, no link traffic or changes to DIAG. Each window
 * pairs 100 polls with exactly their own start-to-start intervals. Poll
 * time includes preemption. Read the same even sequence before/after. */
typedef struct {
    uint32_t span_cycles,min_period_cycles,max_period_cycles;
    uint32_t poll_cycles,max_poll_cycles,late_intervals,overruns;
} chassis_window_t;
volatile struct {
    uint32_t sequence;
    chassis_window_t last;
    uint32_t discarded;
} g_chassis_timing;

void chassis_task(void *argument)
{
    uint32_t next=osKernelGetTickCount();
    uint32_t prior=0,cost=0,n=0;
    chassis_window_t w={0};
    uint8_t have=0;
    (void)argument;
    for(;;) {
        safety_beat(SAFETY_BEAT_CHASSIS);
        uint32_t start=DWT->CYCCNT;
        chassis_poll(HAL_GetTick());
        uint32_t end=DWT->CYCCNT;
        if(have) {
            uint32_t gap=start-prior;
            const uint32_t period=180000U*CHASSIS_TASK_PERIOD_MS;
            if(!gap || !cost || cost>gap || gap>=180000000U || gap>UINT32_MAX-w.span_cycles) {
                ++g_chassis_timing.discarded;
                n=0;
                w=(chassis_window_t){0};
            } else {
                if(!n || gap<w.min_period_cycles) w.min_period_cycles=gap;
                if(gap>w.max_period_cycles) w.max_period_cycles=gap;
                if(cost>w.max_poll_cycles) w.max_poll_cycles=cost;
                w.span_cycles+=gap;
                w.poll_cycles+=cost;
                w.late_intervals+=gap>=period+period/2U;
                w.overruns+=cost>=period;
                if(++n==100U) {
                    ++g_chassis_timing.sequence;
                    g_chassis_timing.last=w;
                    ++g_chassis_timing.sequence;
                    n=0;
                    w=(chassis_window_t){0};
                }
            }
        }
        have=1;
        prior=start;
        cost=end-start;
        system_wait_period(&next,CHASSIS_TASK_PERIOD_MS);
    }
}

void chassis_snapshot(robot_state_t *s,diag_t *d)
{
    taskENTER_CRITICAL();
    const pose_ekf_t *e=&drive.ekf;
    const ops_sample_t *m=&drive.last;
    const trajectory_t *t=&drive.path;
    if(s) {
        s->ops_age_ms=e->valid?sat16(HAL_GetTick()-e->stamp):65535;
        s->ops_seq=m->seq; s->ops_epoch_id=e->epoch;
        if((drive.active || ctl.test) && !ctl.kill && !safety_is_estop()) s->sys_flags|=R1_EN;
        if(motor_bus_chassis_stopped() && !motor_bus_chassis_settling()) s->sys_flags|=R1_STOPPED;
        if(motor_bus_chassis_ready() && !motor_bus_chassis_fault()) s->sys_flags|=R1_MOTORS;
        if(s->ops_age_ms<=60) {
            s->sys_flags|=R1_OPS;
            if(m->pose.flags&2) s->sys_flags|=R1_ZUPT;
            if(e->gyro) s->sys_flags|=R1_GYRO;
            if(e->fused) s->sys_flags|=R1_FUSED;
        }
        if(e->slip) s->sys_flags|=R1_SLIP;
        if(drive.output.cbf) s->sys_flags|=R1_CBF;
        s->x_cmm=(int32_t)lroundf(e->x[0]*1.e5f);
        s->y_cmm=(int32_t)lroundf(e->x[1]*1.e5f);
        s->yaw_mdeg=(int32_t)lroundf(e->x[2]*(1000.f/RAD));
        s->vx_mms=short_sat(e->x[3]*1000); s->vy_mms=short_sat(e->x[4]*1000);
        s->wz_cdps=short_sat(e->w*(100.f/RAD));
        s->nullspace_res_mms=short_sat(drive.residual*1000);
        s->wheel_fault_mask=ctl.mask|(motor_bus_chassis_fault()?15:0);
        memcpy(s->wheel_rpm_x10,ctl.rpm,sizeof(ctl.rpm));
        s->token=traj_frame(t)->token; s->state=t->state; s->err=t->err;
        s->seg_idx=t->index; s->seg_count=traj_frame(t)->count;
        s->progress_cmm=(uint32_t)lroundf(1.e5f*(t->completed+t->ref.s));
        s->cte_cmm=short_sat(1.e5f*t->cte);
        s->yaw_err_cdeg=short_sat(t->yaw_err*(100.f/RAD));
        s->cbf_min_h_cmm=short_sat(1.e5f*t->min_h);
        s->limit_flags=t->limits;
        s->scale_x_x10000=e->valid?(uint16_t)lroundf(m->sx*10000):10000;
        s->scale_y_x10000=e->valid?(uint16_t)lroundf(m->sy*10000):10000;
    }
    if(d) {
        d->ops_b53_mdps=m->pose.b53_mdps; d->ops_b52_mdps=m->pose.b52_mdps;
        d->ops_flags=m->pose.flags; d->ops_rx_drops=ops_drops();
        d->rls_kx=(uint16_t)lroundf(drive.rls.kx*10000);
        d->rls_ky=(uint16_t)lroundf(drive.rls.ky*10000);
        d->rls_kw=(uint16_t)lroundf(drive.rls.kw*10000);
        d->rls_cwx=short_sat(drive.rls.cwx*10000);
        d->chassis_max_us=ctl.max_us; d->ekf_max_us=ctl.ekf_us;
    }
    taskEXIT_CRITICAL();
}
