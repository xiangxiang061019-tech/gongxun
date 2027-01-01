/* Continuous source-level integration. No physical ports or probes. */
#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
static unsigned lab_turn,ops_phase_ms,lab_jaw,jaw_deadline,lab_fault;
#include "sweep.h"
void r1_sdf(const double*,int,double,double,double,double,double*);
static double solids[5*40],origin_x,gap=2400.,public_gap=2400.,last_gap=5.;
static unsigned solid_count;
static double drive_x=-100.,drive_z=1000.,scan_speed_min=10.,scan_speed_max;
static unsigned invalid_tray,guarded,drive_ms,fe_until,fe_witness,fe_mask;
static unsigned zero_token,zero_us,zero_resumes;
void lab_field(double start_x,double *o,unsigned n){
    assert(n<=40 && (start_x==150. || start_x==2250.));
    origin_x=start_x*.001;
    solid_count=n;
    memcpy(solids,o,n*5*sizeof(double));
}
/* 38-byte 8N1 pose at 460800 bps takes 0.825 ms. Deliver on the next
 * millisecond when running the phase campaign. Preserve the synchronous
 * baseline when ops_phase_ms == 0. The boot transaction is drained first. */
static unsigned deliver_pose(unsigned cmd,uint8_t *bytes,unsigned n)
{
    static unsigned pending;
    static uint8_t flight[38];
    if(!ops_phase_ms) return n;
    assert(!cmd);
    if(pending) {
        assert(!n);
        n=pending;pending=0;
        memcpy(bytes,flight,n);
    } else if(n) {
        assert(n==sizeof(flight) && bytes[3]==1);
        memcpy(flight,bytes,n);
        pending=n;n=0;
    }
    return n;
}
#include "task_support.h"
static unsigned lag_ms,tray_deadline,tray_command,app_started,last_lease;
static unsigned lab_pulses,lab_total,lab_pose,lab_peak,lab_held,lab_pass;
static double delayed[100][4],distance_counts[2],body_rate,body_speed;
static long emitted[2];
static unsigned travel_motion,joined_hw;
/* Safety counters and measurements are independent of firmware diagnostics. */
static unsigned lab_id,lab_active,leg_start,rolling_start[5],rolling_gap,leg_ticks;
static unsigned init_age_ms,rpm_age_ms,max_initial_stale_ms,initial_stale,rolling_n;
static unsigned sync_beats,slot_total,total_early,overlap_ticks,relaxations,phase_busy;
static void wheels(unsigned ms)
{
    unsigned put=ms%100U, take=(ms+100U-lag_ms)%100U;
    for(unsigned i=0;i<4;i++) {
        delayed[put][i]=wheel_target[i];
        wheel_v[i]+=(delayed[take][i]-wheel_v[i])*(1.-exp(-.001/.015));
    }
    const double *v=wheel_v;
    const double k=.25*2*pi*.0375/600.;
    double vx=k*(v[0]+v[1]+v[2]+v[3]),vy=k*(-v[0]+v[1]-v[2]+v[3])/1.45;
    body_rate=k*(-v[0]+v[1]+v[2]-v[3])/.2246;
    body_speed=hypot(vx,vy);
    double mid=yaw_rad+.0005*body_rate;
    double dx=.001*(vx*cos(mid)-vy*sin(mid)),dy=.001*(vx*sin(mid)+vy*cos(mid)),dh=.001*body_rate;
    x_m+=dx; y_m+=dy; yaw_rad+=dh;
    double X=origin_x-y_m,Y=.15+x_m,W=pi/2+yaw_rad;
    if(dx || dy || dh) {
        double g_now[5];
        r1_sdf(solids,(int)solid_count,2400.,X*1000.,Y*1000.,W,g_now);
        audit_sweep(solids,(int)solid_count,X,Y,W,-dy,dx,dh,last_gap,g_now[0],&gap,&public_gap);
        last_gap=g_now[0];
    }
    if(drive.path.state==T_RUNNING || body_speed>.001 || fabs(body_rate)>.005){
        ++drive_ms;
        drive_x=fmax(drive_x,arm_plant[1].p);
        drive_z=fmin(drive_z,arm_plant[0].p);
        if(arm_plant[1].p>5. || arm_plant[0].p<g_r_safe_z_mm){lab_fault=14;return;}
        if(X>=1.05 && X<=1.35 && Y<=.42 && Y>.30){
            scan_speed_min=fmin(body_speed,scan_speed_min);
            scan_speed_max=fmax(body_speed,scan_speed_max);
        }
    }
    if(lift.active && (lift.cmd.flags&ARM_ARCH_WAIT_TRAY) && lift.arch_phase>=ARCH_GUARDED) {
        ++guarded;
        if(hx.moving || abs((int)hx.pos[2]-(int)lift.cmd.tray_pos)>12){++invalid_tray;lab_fault=12;return;}
    }
    for(unsigned j=0;j<2;j++) {
        double alpha=(1+2*j)*pi/4;
        distance_counts[j]+=.001*(-cos(alpha)*vx+sin(alpha)*vy)*1024/(2*pi*.029);
        long pulses=lround(distance_counts[j]),delta=pulses-emitted[j];
        peer_pulses(j,(int)delta);emitted[j]=pulses;
        lab_pulses+=(unsigned)labs(delta);
    }
    if((ms+ops_phase_ms)%10==0) sensor(yaw_rad,body_rate);
    --now; dispatch_peer(0);
}
static void tray_model(unsigned ms)
{
    if(hx.moving && ms>=tray_deadline) {
        hx.moving=0; hx.pos[2]=(uint16_t)tray_command;
    }
    if(ms>=jaw_deadline)lab_jaw=0;
    unsigned jaw=hx.moves[1];
    unsigned moves=hx.moves[2],old=hx.pos[2];
    --now; servo_step();
    if(hx.moves[1]!=jaw){lab_jaw=1;jaw_deadline=ms+120;}
    if(hx.moves[2]!=moves) {
        tray_command=hx.pos[2];
        unsigned d=abs((int)old-(int)tray_command);
        if(d>0) {
            hx.moving=1;
            hx.pos[2]=(uint16_t)old;
            tray_deadline=ms+(d*1000+3499)/3500+35;
        }
    }
}
static void lease(unsigned ms)
{
    if(ms-last_lease<80 || !app_started) return;
    if(drive.path.state==T_RUNNING) {
        traj_ctrl_t t={.action=2,.token=lab_id};
        issue(4,TRAJ_CTRL,++seq62,&t,sizeof t);
    } else {
        sys_cmd_t c={.cmd=4,.arg=1};
        send62(SYS_CTRL,&c,sizeof c,ACK_OK);
    }
    last_lease=ms;
}
static void loop_ms(unsigned ms)
{
    wheels(ms);
    tray_model(ms);
    safety_beat(SAFETY_BEAT_SERVO);
    safety_beat(SAFETY_BEAT_OPS);
    safety_beat(SAFETY_BEAT_RKRX);
    safety_beat(SAFETY_BEAT_RKTX);
    lease(ms);
    if(!(ms%10)) {
        if(wire3>peak_wire) peak_wire=wire3;
        if(slots3>peak_slots) peak_slots=slots3;
        if(slots3+guard3>peak_reserved) peak_reserved=slots3+guard3;
        if(lab_active && guard3) {
            if(slots3>lab_peak)lab_peak=slots3;
            ++sync_beats;slot_total+=slots3;
        }
        slots3=wire3=guard3=0;
        safety_beat(SAFETY_BEAT_CHASSIS);
        chassis_poll(now);
        /* F429 maps all-zero wheel speed to a four-FE stop even while
         * tracking. Only the same live trajectory may issue a correction
         * afterwards. A STOP or ABORT invalidates this witness. */
        if(drive.active && drive.path.state==T_RUNNING && all_zero(drive.output.rpm)) {
            zero_token=traj_frame(&drive.path)->token;
            zero_us=us3;
        }
        if(drive.path.state!=T_RUNNING)zero_token=0;
        ++control_ticks;
        /* Check the received timestamp and one new, consecutive M3
         * tick for every M4 release. Missed and double-counted frames fail. */
        static unsigned prev;
        unsigned age=ops_phase_ms ? ops_phase_ms-1U:0U;
        if(tick-ops_phase_ms==wire_pose.tick_ms && drive.ekf.tick==wire_pose.tick_ms &&
           drive.ekf.valid && (!prev || drive.ekf.tick-prev==10U) && now-drive.ekf.stamp==age) {
            ++lab_pose; prev=drive.ekf.tick;
        }
        else {lab_fault=11;return;}
        safety_beat(SAFETY_BEAT_ARM);
        arm_poll(now);
        if(lift.active && (lift.cmd.flags&ARM_ARCH_WAIT_TRAY)) {
            if(lift.arch_phase>=ARCH_GUARDED) {
                if(!servo_tray_ready(lift.cmd.tray_pos) || hx.moving ||
                   abs((int)hx.pos[2]-(int)lift.cmd.tray_pos)>12) {lab_fault=12;return;}
                ++lab_pass;
            }
            if(lift.arch_phase==ARCH_CRUISE && hx.moving) ++lab_held;
        }
        if(drive.path.state==T_RUNNING) {
            ++leg_ticks;
            if(drive.path.limits&2U)++relaxations;
            if(leg_ticks<=5) {
                if(drive.age>init_age_ms)init_age_ms=drive.age;
                if(drive.age>60) {
                    unsigned elapsed=ms-leg_start;
                    ++initial_stale;
                    if(elapsed>max_initial_stale_ms)max_initial_stale_ms=elapsed;
                }
            } else if(drive.age>rpm_age_ms)rpm_age_ms=drive.age;
            if(lab_active && drive.path.index>0 && drive.path.index>lab_active-1) {
                ++joined_hw;
                lab_active++;
                if(body_speed<=.01) {lab_fault=13;return;}
            }
            if(arm_is_busy())++travel_motion;
            if(hx.moving)++overlap_ticks;
            if(hx.moving && arm_is_busy())++phase_busy;
        }
        if(drive.path.state==T_FAULT)lab_fault=100+drive.path.err;
        if(!drive.ekf.valid || drive.ekf.hard)lab_fault=15;
        if(g[0].fault || g[1].fault || g[2].fault)lab_fault=16;
    }
    rk_tx_poll(now);
    safety_sample(now,0); ++checks;
    if(safety_is_estop())lab_fault=17;
}
static void report_fault(void)
{
    fprintf(stderr,"LAB ms=%u fault=%u tick=%u pose=%u ekf=%u scene=%u/%u stage=%d/%d/%d "
       "fault=%d/%d/%d detail=%d/%d/%d phase=%u XZR=%.4f/%.4f/%.4f ready=%d mask=%d\n",
       us3/1000,lab_fault,tick,wire_pose.tick_ms,drive.ekf.tick,drive.path.state,drive.path.err,
       g[0].state,g[1].state,g[2].state,g[0].fault,g[1].fault,g[2].fault,g[0].profile_fault_detail,
       g[1].profile_fault_detail,g[2].profile_fault_detail,lift.arch_phase,arm_plant[1].p,arm_plant[0].p,arm_plant[2].p,
       arm_chassis_permitted(),stop_mask);
}
int lab_init(unsigned lag,unsigned turn,unsigned phase_ms)
{
    assert(lag<=65 && turn>=20 && turn<=100);
    lag_ms=lag;lab_turn=turn;
    now=100; system_init(); reset_boards();
    for(unsigned i=0;i<40;i++) idle_step(1);
    command((ops_cmd_t){.cmd=2});
    /* Start the F103 sampling phase at rest. The two rates then remain 100 Hz. */
    assert(phase_ms<=10);
    ops_phase_ms=phase_ms;
    for(unsigned i=1;i<=ops_phase_ms;++i) {
        if(i==10)sensor(0,0);
        dispatch_peer(0);
    }
    tx_task_id=osThreadGetId();
    assert(motor_bus_x42s_transport_init()==HAL_OK);
    motor_ready();
    hx.previous=io[6].starts;
    hx.torque[1]=hx.torque[2]=1;
    hx.pos[1]=2070;hx.pos[2]=682;
    arm_plant[0].p=134;arm_plant[2].p=90;
    epoch_ms=now;
    for(unsigned i=0;i<3;i++) {
        g[i].homed=1;g[i].state=ARM_STATE_READY;g[i].flags=ARM_FLAG_HOMED|ARM_FLAG_MOTOR_OK;
        g[i].pos_mm=g[i].target_mm=(float)arm_plant[i].p;
        g[i].pos_tenths=arm_mm_to_tenths(i,g[i].pos_mm);
        g[i].next_pos_ms=now+ARM_POSITION_POLL_MS;
        cache_store_position(5+i,g[i].pos_tenths);cache_store_status(5+i,3);
    }
    assert(!ops_referencing());
    return 0;
}
int lab_step(double *out)
{
    unsigned ms=++lab_total;
    for(unsigned i=0;i<100 && !lab_fault;i++) {
        us3+=10;
        now=epoch_ms+us3/1000;
        test_dwt.CYCCNT=us3*180;
        integrate_motors();
        if(tc_at && us3>=tc_at) { tc_at=0; motor_bus_x42s_uart_tx_complete(); }
        if(rx_at && us3>=rx_at) { rx_at=0; inject(3,resp,resp_n); ++acks; }
        if(!(us3%1000))loop_ms(ms);
        if(lab_fault)break;
        safety_beat(SAFETY_BEAT_MOTOR_BUS);
        service_bus();
        if(seen3!=io[3].starts) {
            seen3=io[3].starts;
            if(io[3].wire[0]>=5 && io[3].wire[1]==X42S_STOP) {
                unsigned bit=1U<<(io[3].wire[0]-5);
                if(lab_total>fe_until || !(fe_mask&bit)){lab_fault=18;break;}
                ++fe_witness;
            }
            if(drive.path.state==T_RUNNING && io[3].wire[0]<=4 && io[3].wire[1]==X42S_READ_RPM) {
                unsigned i=io[3].wire[0];
                assert(i>0);
                if(rolling_start[i] && us3-rolling_start[i]>rolling_gap)rolling_gap=us3-rolling_start[i];
                rolling_start[i]=us3;
                ++rolling_n;
            }
            launch();
        }
    }
    if(lab_fault){report_fault();return (int)lab_fault;}
    out[0]=x_m;out[1]=y_m;out[2]=yaw_rad;out[3]=body_speed;out[4]=body_rate;
    out[5]=drive.path.state;out[6]=arm_is_busy();out[7]=chassis_stationary();
    out[8]=arm_chassis_permitted();out[9]=arm_plant[0].p;out[10]=arm_plant[1].p;out[11]=arm_plant[2].p;
    out[12]=servo_grasp_ok();out[13]=servo_empty_confirmed();out[14]=hx.pos[2];
    out[15]=hx.moving;out[16]=control_ticks;out[17]=lab_pose;out[18]=edges;out[19]=lab_peak;
    out[20]=acks;out[21]=seen3;out[22]=disable_count;out[23]=query_timeout_count;out[24]=optional_ack_misses;
    out[25]=lab_held;out[26]=lab_pass;out[27]=checks;out[28]=hx.moves[1];out[29]=hx.moves[2];
    out[30]=lab_pulses;out[31]=joined_hw;out[32]=travel_motion;out[33]=max_rpm;
    out[34]=peak_wire;out[35]=peak_slots;out[36]=peak_reserved;out[37]=drive.ekf.slip;
    out[38]=rolling_gap;out[39]=rpm_age_ms;out[40]=init_age_ms;out[41]=initial_stale;
    out[42]=max_initial_stale_ms;out[43]=rolling_n;out[44]=sync_beats;out[45]=slot_total;
    out[46]=total_early;out[47]=overlap_ticks;out[48]=relaxations;out[49]=phase_busy;
    out[50]=gap;out[51]=public_gap;out[52]=drive_x;out[53]=drive_z;
    out[54]=guarded;out[55]=invalid_tray;out[56]=drive_ms;out[57]=lab_jaw;
    out[61]=fe_witness;out[62]=zero_resumes;
    out[58]=scan_speed_min;out[59]=scan_speed_max;out[60]=rk_tx_drops(0);
    return 0;
}
void chain_snapshot(robot_state_t *,diag_t *,uint32_t);
void lab_state(void *s,void *d){chain_snapshot(s,d,now);}
int lab_advance(unsigned steps,double *out){
    while(steps--){
        int error=lab_step(out);
        if(error)return error;
    }
    return 0;
}
int lab_cmd(unsigned id,const unsigned char *p,unsigned n)
{
    assert(n<=96 && id<=255);
    if(id==TRAJ_CTRL && (p[0]==1 || p[0]==4)) {
        memcpy(&lab_id,p+4,4);
        lab_active=1;stop_mask=0;zero_token=0;
        leg_start=lab_total;leg_ticks=0;
        memset(rolling_start,0,sizeof rolling_start);
        if(arm_is_busy())++total_early;
    }
    if(id==SERVO_CMD && p[0]==1) {
        servo_cmd_t grip;
        memcpy(&grip,p,sizeof grip);
        if(grip.id==1)hx.effort=(grip.pos==1150)?85:0;
    }
    if(id==ARM_CMD && p[0]==4) {
        fe_until=lab_total+40;
        fe_mask=(p[1]==255 || lift.active)?7U:1U<<p[1];
    }
    app_started=1;
    last_lease=lab_total;
    issue(4,(uint8_t)id,++seq62,p,n);
    rk_tx_poll(now);
    cmd_ack_t r;
    memcpy(&r,io[4].wire+8,sizeof r);
    if(io[4].wire[3]!=CMD_ACK || r.req_seq!=seq62 || r.req_type!=id)return -1;
    return r.code;
}
