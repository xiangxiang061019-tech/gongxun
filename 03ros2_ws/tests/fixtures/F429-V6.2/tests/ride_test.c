/* Actual RK + OPS ingress, RTOS polling functions, HX/UART3 DMA owner,
 * watchdog and arm streams. Simulated 10 us events, no hardware I/O. */
#define main link_regression_main
#define TEST_TIMED_MOTOR
#include "link_test.c"
#undef main

static uint32_t us3,epoch_ms,tc_at,rx_at,seen3,wire3,slots3,guard3,peak_wire,peak_slots,peak_reserved;
static uint32_t count100,acks,edges,prev_sync,max_sync,freshest[5],max_rpm,stop_mask,
                x_sample,first_fe,disable_count,reads_x,control_ticks,checks;
static uint16_t seq62=500;
static uint8_t resp[10];
static unsigned resp_n;
static double wheel_v[4],wheel_target[4],preload[4],x_m,y_m,yaw_rad;
static struct motor {
    double p,v,aim,cap,accel,goal;
    unsigned feed,fd,locked;
} arm_plant[3];

static unsigned at_wire(unsigned n)
{
    const unsigned brr=(45000000U+MOTOR_BUS_UART_BAUDRATE/2U)/MOTOR_BUS_UART_BAUDRATE;
    return (n*10U*brr+44U)/45U;
}
static uint16_t be16(const uint8_t *p) { return 256U*p[0]+p[1]; }
static void launch(void)
{
    assert(!tc_at && !rx_at && phase==BUS_TX);
    const uint8_t *p=io[3].wire;
    unsigned n=io[3].n,fn=p[1],id=p[0],rxid=id;
    assert(p[n-1]==0x6b);
    if(fn==X42S_SYNC) rxid=1;
    resp_n=motor_bus_reply_length(fn);
    assert(resp_n>=4 && resp_n<=8);
    memset(resp,0,sizeof resp);
    resp[0]=(uint8_t)rxid;resp[1]=(uint8_t)fn;resp[2]=2;resp[resp_n-1]=0x6b;
    unsigned turn=50;
    tc_at=us3+at_wire(n);
    rx_at=tc_at+turn+at_wire(resp_n);
    wire3+=at_wire(n)+at_wire(resp_n);
    slots3+=((rx_at-us3+9)/10)*10+MOTOR_BUS_FRAME_GAP_US;
    if(fn==X42S_SYNC) {
        memcpy(wheel_target,preload,sizeof preload);
        if(prev_sync && us3-prev_sync>max_sync) max_sync=us3-prev_sync;
        prev_sync=us3;
        guard3=4000-((turn+at_wire(resp_n)+9)/10)*10-MOTOR_BUS_FRAME_GAP_US;
        if(us3>=400000 && us3<3200000) ++count100;
        ++edges;
    } else if(id<=4) {
        unsigned i=0;
        while(i<4 && addresses[i]!=id) ++i;
        assert(i<4);
        if(fn==X42S_VELOCITY) {
            assert(p[7] && n==9 && !stop_mask);
            preload[i]=(p[2]?-1.:1.)*(i==1?-1.:1.)*be16(p+5);
        } else if(fn==X42S_STOP) {
            if(p[3]) preload[i]=0;
            else {
                wheel_target[i]=0;
                if(!stop_mask) first_fe=us3;
                stop_mask|=1U<<(id-1);
            }
        } else if(fn==X42S_READ_RPM) {
            if(freshest[id] && us3-freshest[id]>max_rpm) max_rpm=us3-freshest[id];
            freshest[id]=us3;
            int value=(int)lround(wheel_v[i])*(i==1 || i==2 ? -1:1);
            resp[2]=value<0;
            motor_bus_put_u16(resp+3,(uint16_t)abs(value));
        } else { assert(fn==X42S_READ_STATUS);resp[2]=3; }
    } else {
        unsigned a=id-5;
        assert(a<3);
        struct motor *m=arm_plant+a;
        double pitch=g_mpr[a];
        if(id==5 && fn==X42S_ENABLE && !p[3]) ++disable_count;
        if(fn==X42S_VELOCITY) {
            m->aim=(p[2]?-1.:1.)*be16(p+5)*pitch/600.;
            m->accel=be16(p+3)*pitch/60.;
            m->locked=0; ++m->feed;
        } else if(fn==X42S_TRAJECTORY_POSITION) {
            assert(p[13]==1 && !p[14]);
            int32_t ticks=(int32_t)(65536U*be16(p+9)+be16(p+11));
            m->locked=1;
            m->goal=arm_tenths_to_mm(a,p[2]?-ticks:ticks);
            m->cap=be16(p+7)*pitch/600.;
            m->accel=be16(p+3)*pitch/60.;
            ++m->fd;
        } else if(fn==X42S_READ_POSITION) {
            int32_t ticks=arm_mm_to_tenths(a,(float)m->p);
            if(a==1) ++reads_x;
            resp[2]=ticks<0;
            motor_bus_put_u32(resp+3,(uint32_t)abs(ticks));
        } else if(fn==X42S_READ_STATUS) {
            resp[2]=1U|((m->locked && fabs(m->p-m->goal)<.04 && fabs(m->v)<1.)?2U:0U);
        } else if(fn==X42S_READ_PHASE_CURRENT) motor_bus_put_u16(resp+2,480);
        else {
            fprintf(stderr,"unexpected arm TX ms=%u id=%u fn=%x err=%u detail=%u\n",
                us3/1000,id,fn,g[a].fault,g[a].profile_fault_detail);
            assert(0);
        }
    }
}
static void integrate_motors(void)
{
    for(unsigned a=0;a<3;a++) {
        struct motor *m=arm_plant+a;
        double rem=m->goal-m->p;
        if(m->locked) m->aim=copysign(fmin(m->cap,sqrt(2*m->accel*fabs(rem))),rem);
        double prev=m->v;
        m->v+=fmin(1.e-5*m->accel,fmax(-1.e-5*m->accel,m->aim-prev));
        double dp=.000005*(prev+m->v);
        if(m->locked && fabs(rem)<=fabs(dp)+1.e-6) { m->p=m->goal;m->v=0; }
        else m->p+=dp;
    }
    if(us3%1000) return;
    for(unsigned i=0;i<4;i++) wheel_v[i]+=(wheel_target[i]-wheel_v[i])*(1.-exp(-.001/.015));
    const double *v=wheel_v;
    const double k=.00025*CHASSIS_WHEEL_MPS_PER_X10;
    double dx=k*(v[0]+v[1]+v[2]+v[3]),dy=k*(-v[0]+v[1]-v[2]+v[3])/1.45;
    yaw_rad+=k*(-v[0]+v[1]+v[2]-v[3])/.2246;
    x_m+=dx*cos(yaw_rad)-dy*sin(yaw_rad);
    y_m+=dx*sin(yaw_rad)+dy*cos(yaw_rad);
}
static void send62(unsigned type,const void *p,unsigned size,unsigned result)
{
    issue(4,type,++seq62,p,size);
    expect(4,seq62,type,result);
}
static void move62(unsigned a,int32_t value,unsigned rc)
{
    arm_cmd_t c={.cmd=ARM_SINGLE,.axis=a};
    c.target[a]=value;
    send62(ARM_CMD,&c,sizeof c,rc);
}
static void begin62(void)
{
    traj_begin_t b={.count=1,.token=62,.timeout_ms=14000,.x_sign=1,.y_sign=1,.yaw_sign=1,
                    .max_v=.3f,.max_w=2.f};
    traj_seg_t s={.sub=1,.token=62,.tax=1.6f,.tbx=1.6f,.bx=1.6f,.length=1.6f,.v_peak=.3f,.a_max=.7f};
    uint16_t crc=r1_crc(r1_crc(0xffff,&b,sizeof b),&s,sizeof s);
    traj_commit_t end={2,0,crc,62};
    traj_ctrl_t c={.action=1,.token=62};
    send62(TRAJ_UPLOAD,&b,sizeof b,0);
    send62(TRAJ_UPLOAD,&s,sizeof s,0);
    send62(TRAJ_UPLOAD,&end,sizeof end,0);
    send62(TRAJ_CTRL,&c,sizeof c,0);
    assert(drive.path.state==T_RUNNING && !motor_bus_chassis_moving());
    move62(1,1000,BUSY);
    move62(0,9999,Z_LOW);
}
static void tasks62(unsigned ms)
{
    --now; servo_step();
    safety_beat(SAFETY_BEAT_SERVO);
    safety_beat(SAFETY_BEAT_OPS);
    safety_beat(SAFETY_BEAT_RKRX);
    safety_beat(SAFETY_BEAT_RKTX);
    if(!(ms%10)) {
        if(wire3>peak_wire) peak_wire=wire3;
        if(slots3>peak_slots) peak_slots=slots3;
        if(slots3+guard3>peak_reserved) peak_reserved=slots3+guard3;
        wire3=slots3=guard3=0;
        pose(3,(int32_t)lround(x_m*1.e5),(int32_t)lround(y_m*1.e5),(int32_t)lround(yaw_rad*1000/RAD));
        if(ms==200) begin62();
        if(ms>200 && ms<3200 && ms%80==0) {
            traj_ctrl_t c={.action=2,.token=62};
            issue(4,TRAJ_CTRL,++seq62,&c,sizeof c);
        }
        if(ms==500) {
            assert(motor_bus_chassis_moving() && chassis_has_command());
            move62(1,1000,BUSY);
            move62(0,9999,Z_LOW);
#ifdef TEST_GROUP_TRAVEL
            arm_cmd_t arc={.cmd=ARM_ARCH,.flags=ARM_ARCH_WAIT_TRAY,.gate=11000,
              .cruise=15000,.target={15000,1000,9000},.margin=1000,.tray_pos=2150,.tray_spd=450};
            send62(ARM_CMD,&arc,sizeof arc,BUSY);
            arc.target[1]=0;arc.target[0]=9999;
            send62(ARM_CMD,&arc,sizeof arc,Z_LOW);
            arc.target[0]=15000;
            send62(ARM_CMD,&arc,sizeof arc,0);
#else
            move62(0,15000,0);
            move62(2,9000,0);
#endif
            /* ChassisTask outranks ArmTask. Check safety while the
             * accepted group still has all three axes reserved. */
            assert(arm_chassis_permitted() && arm_is_busy() && !lift.active);
            move62(1,1000,BUSY);
            arm_cmd_t cfg={.cmd=ARM_CONFIG,.axis=5,.target={35}};
            send62(ARM_CMD,&cfg,sizeof cfg,BUSY);
        }
        if(ms>=500 && !(ms%100)) printf("ms=%u Z %.4f tag=%u p=%u R %.4f tag=%u p=%u status_ms=%u/%u sample_ms=%u/%u drive=%u\n",
            ms,arm_plant[0].p,g[0].state,profiles[0].phase,arm_plant[2].p,g[2].state,profiles[2].phase,
            now-axis_cache[5].status_ms,now-axis_cache[7].status_ms,now-axis_cache[5].position_ms,
            now-axis_cache[7].position_ms,drive.path.state);
        if(ms==2950) {
            assert(!arm_is_busy() && !g[0].fault && !g[2].fault);
            assert(fabs(arm_plant[0].p-150)<.08 && fabs(arm_plant[2].p-90)<.08);
            assert(arm_plant[0].fd && arm_plant[2].fd && arm_plant[0].feed && arm_plant[2].feed);
            move62(1,1000,BUSY);
            move62(0,9999,Z_LOW);
        }
        if(ms==3000) arm_plant[1].p=5.;
        if(ms==3200) arm_plant[1].p=5.+1./90.;
        safety_beat(SAFETY_BEAT_ARM);
        arm_poll(now);
        safety_beat(SAFETY_BEAT_CHASSIS);
        chassis_poll(now);
        ++control_ticks;
        if(ms>=200 && ms<=3200) {
            if(drive.path.state!=T_RUNNING) fprintf(stderr,"early halt at %u code=%u x_age=%u z=%f state=%u/%u/%u phase=%u/%u/%u\n",
                    ms,drive.path.err,now-axis_cache[6].position_ms,g[0].pos_mm,g[0].state,g[1].state,g[2].state,
                    profiles[0].phase,profiles[1].phase,profiles[2].phase);
            if(stop_mask || g[0].fault || g[2].fault)
                fprintf(stderr,"ERR t=%u stop=%u faults=%u/%u details=%u/%u Z=%f height=%u envelope=%u raw=%d at=%u valid=%u\n",
                  ms,stop_mask,g[0].fault,g[2].fault,g[0].profile_fault_detail,g[2].profile_fault_detail,
                  g[0].pos_mm,arm_z_safe_for_rotate(),arm_chassis_permitted(),axis_cache[5].position,
                  now-axis_cache[5].position_ms,axis_cache[5].position_valid);
            assert(drive.path.state==T_RUNNING && !stop_mask && !g[0].fault && !g[2].fault);
            assert(drive.ekf.stamp==now && drive.age<=60 && !drive.ekf.hard);
        }
    }
    rk_tx_poll(now);
    safety_sample(now,0); ++checks;
    assert(!safety_is_estop());
}
int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    now=100; system_init(); reset_links();
    g[0]=(arm_axis_rt_t){.homed=1,.state=ARM_STATE_READY};
    move62(0,15000,BAD_PARAM);
    arm_init();
    arm_cmd_t max={.cmd=ARM_CONFIG,.axis=1,.target={15000}};
    send62(ARM_CMD,&max,sizeof max,0);
    rk_tx_poll(now);
    assert(io[4].wire[3]==DIAG_SNAPSHOT);
    tx_task_id=osThreadGetId();
    assert(motor_bus_x42s_transport_init()==HAL_OK);
    motor_ready();
    epoch_ms=now;
    arm_plant[0].p=120.;
    for(unsigned i=0;i<3;i++) {
        g[i].homed=1; g[i].state=ARM_STATE_READY; g[i].flags=ARM_FLAG_HOMED|ARM_FLAG_MOTOR_OK;
        g[i].pos_mm=g[i].target_mm=(float)arm_plant[i].p;
        g[i].pos_tenths=arm_mm_to_tenths(i,g[i].pos_mm);
        cache_store_position(5+i,g[i].pos_tenths);cache_store_status(5+i,3);
    }
    for(us3=0;us3<3320000;us3+=10) {
        now=epoch_ms+us3/1000;
        test_dwt.CYCCNT=us3*180;
        integrate_motors();
        if(tc_at && us3>=tc_at) { tc_at=0; motor_bus_x42s_uart_tx_complete(); }
        if(rx_at && us3>=rx_at) {
            rx_at=0; inject(3,resp,resp_n); ++acks;
            if(resp[0]==6 && resp[1]==X42S_READ_POSITION && be16(resp+5)>450 && !x_sample) x_sample=us3;
        }
        if(!(us3%1000)) tasks62(us3/1000);
        safety_beat(SAFETY_BEAT_MOTOR_BUS);
        service_bus();
        if(us3==x_sample && x_sample) assert(ctl.kill && stop_pending);
        if(seen3!=io[3].starts) { seen3=io[3].starts; launch(); }
    }
    printf("RIDE baud=%u ticks=%u safety=%u state=%u err=%u SYNC=%u/280 total=%u max_interval_us=%u "
           "RPM_gap_us=%u Z/R_F6=%u/%u position=%.3f/%.3f TX=%u RX=%u X_reads=%u X_detection_us=%u FE_us=%u "
           "mask=%u wire_peak_pct=%.2f slot_peak_pct=%.2f reserved_peak_pct=%.2f disable_z=%u timeout=%u misses=%u\n",
        MOTOR_BUS_UART_BAUDRATE,control_ticks,checks,drive.path.state,drive.path.err,count100,edges,max_sync,
        max_rpm,arm_plant[0].feed,arm_plant[2].feed,arm_plant[0].p,arm_plant[2].p,seen3,acks,reads_x,
        x_sample-3200000,first_fe-x_sample,stop_mask,peak_wire/100.,peak_slots/100.,peak_reserved/100.,
        disable_count,query_timeout_count,optional_ack_misses);
    assert(drive.path.state==T_FAULT && drive.path.err==TE_ACTUATOR && !drive.active);
    assert(x_sample>=3200000 && x_sample-3200000<30000 && first_fe>=x_sample && first_fe-x_sample<=1000);
    assert(stop_mask==15 && stopped && !disable_count && !query_timeout_count && !optional_ack_misses);
    assert(peak_wire<4500 && peak_slots<5500 && max_rpm<=60000 && count100==280 &&
           seen3==acks && !mask && !critical_depth);
#ifdef TEST_GROUP_TRAVEL
    assert(hx.moves[2]==1 && servo_tray_ready(2150) && !g[1].fault && !lift.active);
    puts("PASS T_RUNNING coordinated ARM_ARCH Z150 X0 R90 and one tray motion");
#endif
    puts("PASS T_RUNNING Z_MAX default reject -> CONFIG before home 150/90 executed, X10/Z_LOW blocked, 451 counts FE x4, watchdog clean");
    return 0;
}
