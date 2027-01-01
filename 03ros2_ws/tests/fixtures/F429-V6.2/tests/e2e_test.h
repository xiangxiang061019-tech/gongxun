/* Exercise real IRQ ring boundaries, sequence admission and control task
 * publication. The asynchronous bus cache is the simulated device boundary. */
static void dma_test(void)
{
    rk_link_init();
    rx_dma_t *r=&ports[1].dma;
    uint8_t b,values[120]; uint32_t stamp=0;
    for(unsigned i=0;i<120;i++) values[i]=(uint8_t)i;
    uint32_t origin=now;
    for(int i=0;i<17;i++) { inject(1,values+i,1); ++now; }
    assert(r->loss==1);
    for(int i=0;i<16;i++) {
        assert(rx_pop(r,&b,&stamp)==1 && b==i && stamp==origin+i);
    }
    assert(!rx_pop(r,&b,&stamp));
    inject(1,values,4);
    assert(rx_pop(r,&b,&stamp)==-1);
    for(int i=0;i<4;i++) assert(rx_pop(r,&b,&stamp)==1 && b==i && stamp==now);
    inject(1,values,120); inject(1,values,120); inject(1,values,120);
    assert(r->loss>=2);
    while(rx_pop(r,&b,&stamp)) {}
    inject(1,values,1);
    assert(rx_pop(r,&b,&stamp)==-1 && rx_pop(r,&b,&stamp)==1);
    for(unsigned i=0;i<66000;i++) {
        inject(1,values+(i%120),1);
        assert(rx_pop(r,&b,&stamp)==1 && b==i%120);
    }
    assert(r->head==r->tail && r->put==r->get);
    rk_link_debug_uart_error();
    for(unsigned i=0;i<15;i++) rx_service(r,now++);
    assert(r->armed && !r->restart);
    inject(1,values,1);
    assert(rx_pop(r,&b,&stamp)==-1 && rx_pop(r,&b,&stamp)==1 && !b);
    puts("PASS SPSC 16 marks + 256 bytes overflow discontinuity, 66000 single-byte events, HT/TC duplicate and abort recovery");
}
static void parked_z(float height)
{
    int32_t ticks=arm_mm_to_tenths(0,height);
    g[0]=(arm_axis_rt_t){.homed=1,.state=ARM_STATE_READY,.pos_mm=height,
        .target_mm=height,.pos_tenths=ticks};
    axis_cache[5].position_valid=1; axis_cache[5].position=ticks;
    axis_cache[5].position_ms=now;
}
static void motor_ready(void)
{
    if(g[0].homed) axis_cache[5].position_ms=now;
    ready=stopped=1;init_pending=stop_pending=reset_pending=settling=faulted=0;
    group=GROUP_IDLE;
    g[ARM_AXIS_X]=(arm_axis_rt_t){.homed=1,.state=ARM_STATE_READY};
    axis_cache[6].position_valid=1; axis_cache[6].position=0; axis_cache[6].position_ms=now;
    for(unsigned i=1;i<=4;i++) {
        axis_cache[i].rpm_valid=1;
        axis_cache[i].rpm_ms=now;
        axis_cache[i].rpm_x10=0;
    }
}
static void measure_and_run(void)
{
    now+=10; pose(8,0,0,0);
    now+=10; pose(8,0,0,0);
    axis_cache[5].position_ms=axis_cache[6].position_ms=now;
    chassis_poll(now);
}
static void command_test(void)
{
    now+=100;
    rk_link_init(); rk_tx_init(); ops_link_init(); safety_init(); chassis_init();
    arm_init(); motor_ready(); parked_z(134.f);
    measure_and_run();
    assert(drive.ekf.valid && chassis_stationary());
    manual_t twist={.vx_mms=400,.flags=1,.ttl_ms=60};
    issue(4,CHASSIS_MANUAL,100,&twist,sizeof twist);
    measure_and_run();
    assert(ctl.enabled && drive.active && requested[0]>0 && requested[1]<0);
    measure_and_run(); assert(drive.active);
    measure_and_run(); assert(!drive.active && !ctl.enabled && all_zero((const int16_t*)requested));
    motor_ready();
    traj_begin_t b={.count=1,.token=44,.timeout_ms=5000,.x_sign=1,.y_sign=1,.yaw_sign=1,.max_v=.8f,.max_w=3};
    traj_seg_t s={.sub=1,.token=44,.flags=CBF_EN,.tax=.5f,.bx=.5f,.tbx=.5f,
        .length=.5f,.v_peak=.5f,.a_max=1,.left=16500,.right=16500,.margin=200,.gamma=500};
    uint16_t crc=r1_crc(r1_crc(65535,&b,sizeof b),&s,sizeof s);
    traj_commit_t end={2,0,crc,44};
    issue(4,TRAJ_UPLOAD,101,&b,sizeof b); expect(4,101,TRAJ_UPLOAD,0);
    issue(4,TRAJ_UPLOAD,102,&s,sizeof s); expect(4,102,TRAJ_UPLOAD,0);
    issue(4,TRAJ_UPLOAD,103,&end,sizeof end); expect(4,103,TRAJ_UPLOAD,0);
    traj_ctrl_t action={.action=1,.token=44};
    issue(4,TRAJ_CTRL,104,&action,sizeof action); expect(4,104,TRAJ_CTRL,0);
    action.action=2;
    for(int i=0;i<3;i++) {
        measure_and_run();
        assert(drive.active && drive.path.state==T_RUNNING);
    }
    uint32_t old=drive.path.pulse_ms;
    issue(1,TRAJ_CTRL,105,&action,sizeof action);
    assert(drive.path.pulse_ms==old);
    issue(4,TRAJ_CTRL,105,&action,sizeof action);
    assert(drive.path.pulse_ms==now);
    issue(4,CHASSIS_MANUAL,106,&twist,sizeof twist);
    assert(!ctl.enabled && drive.path.state==T_RUNNING);
    for(int i=0;i<11;i++) measure_and_run();
    assert(!drive.active && drive.path.err==TE_LEASE && all_zero((const int16_t*)requested));
    motor_ready();
    ops_cmd_t zero={.cmd=1};
    issue(4,OPS_CTRL,107,&zero,sizeof zero);
    ops_link_poll();
    int req=peer_cmd(io[2].wire,io[2].n,&zero);
    assert(req>=0);
    peer_ack((req+1)&65535,1,9,0);
    peer_ack(req,1,9,0);
    assert(ops_referencing());
    now+=10; pose(10,1500,0,0); chassis_poll(now);
    assert(ops_referencing() && drive.ekf.epoch==8);
    now+=501; ops_link_poll(); expect(4,107,OPS_CTRL,OPS_FAULT);
    assert(!ops_referencing());
    issue(4,OPS_CTRL,108,&zero,sizeof zero);
    expect(4,108,OPS_CTRL,OPS_FAULT);
    now+=1;
    motor_ready();
    issue(4,CHASSIS_MANUAL,109,&twist,sizeof twist);
    assert(ctl.enabled);
    for(unsigned k=0;k<SAFETY_BEAT_COUNT;k++) safety_beat(k);
    now+=201; safety_sample(now,0);
    assert(safety_is_estop() && !chassis_has_command());
    assert(!critical_depth && !mask);
    puts("PASS actual command path: manual 60 ms / BEGIN SEG COMMIT START PULSE / lease / wrong epoch / timeout / ESTOP");
}
#include <time.h>
/* Measure the host cost in batches. Input enqueue and the fake encoder update
 * are INCLUDED. The trace of the ARM executable is a separate measurement. */
static void cpu_test(void)
{
    for(unsigned test=0;test<4;test++) {
        const unsigned count=test==3 ? 4:1;
        rk_link_init(); rk_tx_init(); ops_link_init(); safety_init(); chassis_init();
        arm_init(); motor_ready(); parked_z(134.f);
        unsigned off=test==2?85:0; /* 0.85 mm inside nominal inflated barrier */
        now+=10; pose(2,0,(int32_t)off,0); chassis_poll(now);
        uint16_t width=test==2?14250:18000;
        traj_begin_t b={.count=1,.token=77,.timeout_ms=40000,.x_sign=1,.y_sign=1,.yaw_sign=1,.max_v=.8f,.max_w=3};
        traj_seg_t s={.sub=1,.token=77,.flags=CBF_EN,.tax=.5f,.bx=.5f,.tbx=.5f,
            .length=.5f,.v_peak=.5f,.a_max=1,.left=width,.right=width,.margin=200,.gamma=500};
        uint16_t crc=r1_crc(r1_crc(65535,&b,sizeof b),&s,sizeof s);
        traj_commit_t end={2,0,crc,77};
        if(test) {
            assert(!chassis_upload((const uint8_t*)&b,sizeof b,0));
            assert(!chassis_upload((const uint8_t*)&s,sizeof s,0));
            assert(!chassis_upload((const uint8_t*)&end,sizeof end,0));
            assert(!chassis_action(&(traj_ctrl_t){.action=1,.token=77},0,now));
        }
        clock_t begin=clock(),last=begin,worst=0;
        unsigned cbf=0;
        const unsigned batches=12,n=4000;
        for(unsigned batch=0;batch<batches;batch++) {
            for(unsigned j=0;j<n;j++) {
                for(unsigned k=0;k<count;k++) {
                    now+=10;
                    ops_pose_t o={.tick_ms=now,.epoch_id=2,.flags=0x3b,.y_cmm=(int32_t)off};
                    ops_receive(0,OPS_POSE,++peer_seq,(const uint8_t*)&o,sizeof o,now,1);
                }
                axis_cache[5].position_ms=axis_cache[6].position_ms=now;
                for(int i=1;i<=4;i++) axis_cache[i].rpm_ms=now-2;
                drive.path.elapsed=.2f;
                drive.path.start_ms=drive.path.pulse_ms=now;
                chassis_poll(now);
                cbf+=drive.output.cbf;
                assert(drive.active==(test!=0));
            }
            clock_t current=clock();
            if(current-last>worst) worst=current-last;
            last=current;
        }
        const char *label[]={"idle","straight","wall","backlog"};
        assert(test!=2 || cbf>0);
        assert(drive.ekf.accepted==1+count*n*batches);
        printf("HOST chassis=%s samples=%u ticks=%u cbf=%u mean_us=%.5f slowest_batch_us=%.5f\n",
            label[test],count,n*batches,cbf,(last-begin)*1.e6/(CLOCKS_PER_SEC*n*batches),
            worst*1.e6/(CLOCKS_PER_SEC*n));
    }
}
extern void peer_start(void);
extern unsigned peer_step(uint32_t,const uint8_t*,unsigned,uint8_t*);

static void ops_session_test(void)
{
    uint8_t data[128];
    rk_link_init(); rk_tx_init(); ops_link_init(); safety_init(); chassis_init();
    arm_init(); motor_ready();
    peer_start();
    uint32_t tick=0;
    unsigned received=0;
    while(tick<10000U) {
        ++now;
        unsigned n=peer_step(++tick,NULL,0,data);
        if(n) {
            assert(n==38 && data[3]==OPS_POSE && tick%10==1);
            ++received;
            inject(2,data,4); inject(2,data+4,n-4);
        }
        if(tick%2==0) ops_link_poll();
        if(tick%10==0) { motor_ready(); chassis_poll(now); }
    }
    assert(received==1000 && drive.ekf.accepted==1000 && !ops_drops() && drive.ekf.epoch==1);
    assert(drive.last.pose.b53_mdps==15 && drive.last.pose.b52_mdps==-20 && drive.ekf.gyro);
    const int32_t coords[]={12345,-6789,90000};
    for(unsigned j=0;j<4;j++) {
        uint16_t seq=(uint16_t)(100+j);
        ops_cmd_t c={.cmd=j==0?2:j==1?1:5};
        if(j==0) memcpy(c.arg,coords,sizeof coords);
        if(j==3) c.arg[0]=1; /* rejected by the peer GET_CAL argument checker */
        unsigned sent=io[2].starts;
        motor_ready();
        issue(4,OPS_CTRL,seq,&c,sizeof c);
        ops_link_poll();
        assert(io[2].starts==sent+1 && io[2].n==38);
        ++now;
        unsigned n=peer_step(++tick,io[2].wire,io[2].n,data);
        assert(n>=42 && data[3]==OPS_ACK);
        inject(2,data,42); ops_link_poll();
        if(j<2) {
            assert(ops_referencing() && n==80 && data[45]==OPS_POSE);
            inject(2,data+42,n-42);
            ops_link_poll();
            assert(ops_referencing());
            drive.ekf.x[5]=.0045f;
            drive.ekf.P[5][5]=.00000035f;
            chassis_poll(now);
            assert(!ops_referencing() && drive.ekf.epoch==2+j);
            assert(drive.ekf.x[5]==.0045f && drive.ekf.P[5][5]==.00000035f);
            assert(!drive.ekf.x[3] && !drive.ekf.x[4]);
            robot_state_t s={0};
            chassis_snapshot(&s,NULL);
            assert(s.x_cmm==(j?0:coords[0]) && s.y_cmm==(j?0:coords[1]) &&
                   s.yaw_mdeg==(j?0:coords[2]));
        }
        cmd_ack_t ack=expect(4,seq,OPS_CTRL,j==3 ? OPS_FAULT:ACK_OK);
        assert(ack.detail==(j==3 ? 1:j==0 ? 2:3));
    }
    puts("PASS actual Ops9_tick/Control/Link 1000 poses in 10 s, SET_POSE -> epoch 2, ZERO -> 3, GET_CAL + NAK");
}
