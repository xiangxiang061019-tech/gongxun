/* Include after the whole-stack in-memory UART harness. */
static void reset_links(void)
{
    now+=1000;
    rk_link_init(); rk_tx_init(); ops_link_init(); safety_init(); chassis_init();
    arm_init(); motor_ready(); servo_init();
}
static void owner_test(void)
{
    reset_links();
    parked_z(134.f);
    manual_t m={.flags=1,.vx_mms=80,.ttl_ms=200};
    expected_owner=0;
    issue(4,CHASSIS_MANUAL,1,&m,sizeof m);
    assert(chassis_has_command());
    uint32_t first=now;
    now+=200; motor_ready();
    issue(1,CHASSIS_MANUAL,2,&m,sizeof m);
    assert(!owner && rk_online(now) && !rk_online(now+1));
    ++now;
    expected_owner=1;
    issue(1,CHASSIS_MANUAL,3,&m,sizeof m);
    assert(owner==1 && rk_online(now) && rk_online(now-1));
    safety_sample(now,0);
    assert(!safety_is_estop());
    ++now;
    expected_owner=0;
    m.res=1;
    issue(4,CHASSIS_MANUAL,4,&m,sizeof m);
    assert(owner==1); /* rejected command rolls back provisional owner */
    m.res=0;
    issue(4,CHASSIS_MANUAL,5,&m,sizeof m);
    assert(!owner && rk_online(now) && first+202==now);
    expected_owner=-1;
    sys_cmd_t subscribe={.cmd=4};
    now+=180;
    issue(1,SYS_CTRL,6,&subscribe,sizeof subscribe);
    expect(1,6,SYS_CTRL,ACK_OK);
    assert(!owner && !rk_online(now+21));
    puts("V6.1 watchdog owner before dispatch, UART4 at 200ms, debug at 201ms, rollback, no debug hijack");
}
static uint8_t timed_tx(void)
{
    if(uart4_due && (int32_t)(now-uart4_due)>=0) {
        uart4_due=0; rk_tx_uart_complete();
    }
    unsigned n=io[4].starts;
    rk_tx_poll(now);
    assert(io[4].starts<=n+1 && !mask && !critical_depth);
    return io[4].starts==n?0:io[4].wire[3];
}
static void diag_test(void)
{
    reset_links();
    delay_uart4=1;
    uint32_t t=now;
    arm_cmd_t a={.cmd=ARM_CONFIG};
    servo_cmd_t grip={.cmd=GRIP_SET_BOUNDS,.id=1,.pos=809,.spd=2888};
    for(unsigned i=1;i<=5;i++) {
        unsigned ty=i==5?SERVO_CMD:ARM_CMD;
        uint32_t start=now;
        if(i==5) issue(4,ty,i,&grip,sizeof grip);
        else {
            a.axis=i; a.target[0]=(int[]){0,14300,7600,10200,0}[i];
            issue(4,ty,i,&a,sizeof a);
        }
        assert(timed_tx()==CMD_ACK && uart4_due);
        cmd_ack_t ack;
        memcpy(&ack,io[4].wire+8,sizeof ack);
        assert(ack.req_seq==i && ack.req_type==ty && ack.code==ACK_OK);
        assert(!timed_tx()); /* DMA still owns ACK */
        ++now;
        assert(timed_tx()==DIAG_SNAPSHOT && uart4_due && now-start<25);
        diag_t d;
        memcpy(&d,io[4].wire+8,sizeof d);
        assert(d.uptime_ms==now && d.z_max_cmm==14300 && d.fw_build_id==0x60002);
        if(i>=2) assert(d.x_max_cmm==7600);
        if(i>=3) assert(d.r_safe_z_cmm==10200);
        if(i>=4) assert(r_precision==0);
        if(i==5) assert(d.grip_closed_raw==809 && d.grip_open_raw==2888);
        while(uart4_due) { ++now; assert(!timed_tx()); }
        assert(now-start<30);
        printf("V6.1 UART4 write=%u ACK->82=1ms complete=%ums z/x/r=%u/%u/%u grip=%u/%u\n",
               i,now-start,d.z_max_cmm,d.x_max_cmm,d.r_safe_z_cmm,d.grip_closed_raw,d.grip_open_raw);
    }
    /* 0x82 has no R_PREC field. Its on-wire echo is bit R1_PREC in 0x81. */
    unsigned before=io[4].types[DIAG_SNAPSHOT],periodic=0,precision_seen=0;
    issue(4,SERVO_CMD,5,&grip,sizeof grip);
    assert(timed_tx()==CMD_ACK);
    a.axis=3; a.target[0]=-1;
    issue(4,ARM_CMD,6,&a,sizeof a);
    ++now; assert(timed_tx()==CMD_ACK && io[4].wire[11]==BAD_PARAM);
    a.target[0]=11111;
    issue(1,ARM_CMD,7,&a,sizeof a);
    expect(1,7,ARM_CMD,ACK_OK);
    for(++now;now<=t+998;now++) {
        unsigned ty=timed_tx();
        if(ty==ROBOT_STATE) {
            robot_state_t state; memcpy(&state,io[4].wire+8,sizeof state);
            assert(!(state.sys_flags&R1_PREC)); ++precision_seen;
        }
        if(ty==DIAG_SNAPSHOT) {
            assert(now-t==250+periodic*500);
            ++periodic;
        }
    }
    assert(periodic==2 && precision_seen && io[4].types[DIAG_SNAPSHOT]==before+2);
    /* Two new writes behind another ACK. Retry its first failed transmission. */
    rk_tx_init(); uart4_due=0;
    sys_cmd_t sub={.cmd=4};
    issue(4,SYS_CTRL,7,&sub,sizeof sub);
    issue(4,ARM_CMD,8,&a,sizeof a);
    issue(4,SERVO_CMD,9,&grip,sizeof grip);
    assert(timed_tx()==CMD_ACK && io[4].wire[8]==7);
    io[4].refuse=1;
    ++now; assert(!timed_tx());
    io[4].refuse=0;
    ++now; assert(!timed_tx());
    ++now; assert(timed_tx()==CMD_ACK && io[4].wire[8]==8);
    ++now; assert(timed_tx()==DIAG_SNAPSHOT);
    ++now; assert(!timed_tx());
    ++now; assert(timed_tx()==CMD_ACK && io[4].wire[8]==9);
    ++now; assert(timed_tx()==DIAG_SNAPSHOT);
    while(uart4_due) { ++now; assert(!timed_tx()); }
    assert(io[4].types[DIAG_SNAPSHOT]==before+4);
    /* A rejected diagnostic DMA start must not consume the readback. */
    a.target[0]=11222;
    issue(4,ARM_CMD,10,&a,sizeof a);
    assert(timed_tx()==CMD_ACK && io[4].wire[8]==10);
    io[4].refuse=1;
    ++now; assert(!timed_tx());
    io[4].refuse=0;
    ++now; assert(timed_tx()==DIAG_SNAPSHOT);
    diag_t latest_diag;
    memcpy(&latest_diag,io[4].wire+8,sizeof latest_diag);
    assert(latest_diag.r_safe_z_cmm==11222);
    while(uart4_due) { ++now; assert(!timed_tx()); }
    delay_uart4=0;
    /* Overflow: the new write must not become an unacknowledged mutation. */
    rk_tx_init();
    for(unsigned i=0;i<16;i++) assert(rk_tx_ack(0,(cmd_ack_t){.req_seq=100+i,.req_type=SYS_CTRL}));
    a.target[0]=11777;
    issue(4,ARM_CMD,11,&a,sizeof a);
    assert(!rk_tx_ack_space() && rk_tx_drops(0)==1 && fabsf(g_r_safe_z_mm-112.22f)<.001f);
    for(unsigned i=0;i<16;i++) expect(4,100+i,SYS_CTRL,ACK_OK);
    ++now; rk_tx_poll(now);
    issue(4,ARM_CMD,11,&a,sizeof a);
    expect(4,11,ARM_CMD,QUEUE_FULL);
    ++now; rk_tx_poll(now);
    assert(io[4].types[DIAG_SNAPSHOT]==before+5);
    puts("V6.1 rejected DIAG start retried, full ACK queue leaves config unchanged PASS");
    puts("V6.1 UART4 5/5 immediate readbacks, R_PREC via 81, periodic=250/750ms, replay/NAK/debug=0, burst+retry PASS");
}
static void mount_test(void)
{
    reset_links();
    ops_cmd_t c={.cmd=6};
    traj_begin_t b={.count=1,.token=29,.timeout_ms=6000,.x_sign=1,.y_sign=1,.yaw_sign=1,
                    .max_v=.40f,.max_w=2,.yaw_offset=-.05f};
    const float values[]={8.f*RAD,9.f*RAD,NAN,INFINITY,-8.f*RAD,0};
    for(unsigned i=0;i<11;i++) {
        if(i<6) {
            float args[3]={1,1,values[i]};
            memcpy(c.arg,args,sizeof args);
            assert(!ops_request(&c,0,i,1));
        } else {
            if(i==7) { b.yaw_offset=.09f; b.x_sign=-1; }
            if(i==8) { b.y_sign=-1; b.x_sign=1; }
            if(i==9) { b.y_sign=1; b.yaw_sign=-1; }
            if(i==10) { b.yaw_sign=1; b.token=0; }
            assert(chassis_upload((uint8_t*)&b,sizeof b,0)==(i==10?BAD_PARAM:ACK_OK));
        }
        now+=10; pose(11,0,0,0);
        ops_sample_t sample;
        assert(ops_take(&sample));
        assert(sample.yaw_offset_rad==(i<4 ? values[0]:i<6 ? values[i]:-.05f));
    }
    puts("V6.1 mount sources +/-8deg, invalid floats, legacy zero, mirrored/failed BEGIN ignored PASS");
}
