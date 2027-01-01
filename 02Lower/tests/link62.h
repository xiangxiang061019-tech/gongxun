/* UART4 -> real configuration queue -> wire-serialized immediate DIAG.
 * Check the captured bytes and end-of-stop-bit time independently. */
static void config62(void)
{
    reset_links();
    delay_uart4=1;
    unsigned echoes=io[4].types[DIAG_SNAPSHOT];
    const uint16_t values[]={35,20,300,300,0,0};
    uint16_t current[2]={0};
    for(unsigned i=0;i<6;i++) {
        unsigned k=i&1,seq=71+i;
        arm_cmd_t c={.cmd=ARM_CONFIG,.axis=5+k,.target={values[i]}};
        uint32_t start=now;
        issue(4,ARM_CMD,seq,&c,sizeof c);
        assert(timed_tx()==CMD_ACK && uart4_due);
        cmd_ack_t ack;
        memcpy(&ack,io[4].wire+8,sizeof ack);
        assert(ack.req_seq==seq && ack.req_type==ARM_CMD && ack.code==ACK_OK);
        assert(!timed_tx());
        ++now;
        assert(timed_tx()==DIAG_SNAPSHOT && io[4].wire[6]==68 && io[4].n==78);
        const uint8_t *d=io[4].wire+8;
        current[k]=values[i];
        assert(d[60]==2 && !d[61] && d[62]==6 && !d[63]);
        assert(d[64]+256*d[65]==current[0] && d[66]+256*d[67]==current[1]);
        while(uart4_due) { ++now; assert(!timed_tx()); }
        assert(now-start<25);
        printf("V6.2 UART4 param=%u value=%u DIAG=68 offsets64/66=%u/%u complete_ms=%u\n",
               c.axis,values[i],current[0],current[1],now-start);
    }
    for(unsigned i=0;i<4;i++) {
        arm_cmd_t c={.cmd=ARM_CONFIG,.axis=5+i%2,.target={i<2?-1:301}};
        issue(4,ARM_CMD,77+i,&c,sizeof c);
        assert(timed_tx()==CMD_ACK && io[4].wire[11]==BAD_PARAM);
        while(uart4_due) { ++now; assert(timed_tx()!=DIAG_SNAPSHOT); }
    }
    while(uart4_due) { ++now; assert(timed_tx()!=DIAG_SNAPSHOT); }
    delay_uart4=0;
    assert(io[4].types[DIAG_SNAPSHOT]==echoes+6 && !g_r_backlash_deg && !g_x_backlash_mm);
    puts("PASS DIAG 6/6 immediate readbacks complete <25ms, invalid 4/4 unchanged");
}

static void idle_guard622(void)
{
    reset_links();
    manual_t m={.flags=1,.vx_mms=100,.ttl_ms=100};
    sys_cmd_t test={.cmd=3,.val0=60,.val1=100};
    traj_ctrl_t move={.action=4,.token=11,.timeout_ms=4000,.dx=100,.vmax=245,.wmax=3200};
    for(unsigned i=0;i<6;i++) {
        parked_z(100.f);
        if(!i) parked_z(60.f);
        if(i==1) g[0].homed=0;
        if(i==2) axis_cache[5].position_valid=0;
        if(i==3) axis_cache[5].position_ms=now-251;
        if(i==4) axis_cache[5].position--;
        if(i==5) g[0].target_mm=99.f;
        assert(!arm_is_busy() && !arm_chassis_permitted());
        assert(chassis_manual(&m,now)==BUSY && chassis_debug(&test,now)==BUSY);
        assert(chassis_action(&move,0,now)==BUSY && !chassis_has_command());
    }
    parked_z(100.f);
    assert(arm_chassis_permitted() && chassis_manual(&m,now)==ACK_OK);
    assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_CONFIG,.axis=3,.target={10001}})==BUSY);
    axis_cache[5].position--;
    chassis_poll(now);
    assert(!chassis_has_command());
    m.flags=0;test.val0=0;
    assert(chassis_manual(&m,now)==ACK_OK && chassis_debug(&test,now)==ACK_OK);
    puts("PASS 622 idle Z 6x3 denials, equality, falling feedback, hot floor and STOP");
}
static void tray62(void)
{
    reset_links();
    memset(&hx,0,sizeof hx);
    hx.previous=io[6].starts;
    hx.pos[2]=2180;
    assert(!servo_tray_ready(2180) && !servo_tray_ready(4096));
    advance_hx(28);
    assert(!servo_tray_ready(2180)); /* torque off */
    assert(servo_set_aux_position(2,2180,500,0));
    assert(!servo_tray_ready(2180));
    assert(servo_tray_claim(2180) && servo_tray_start(2180,500));
    assert(!servo_set_aux_position(2,2100,500,0));
    for(unsigned i=0;i<12 && !hx.moves[2];i++) servo_step();
    assert(hx.moves[2]==1 && !servo_tray_ready(2180));
    servo_step();
    assert(!servo_tray_ready(2180)); /* ACK alone */
    advance_hx(24);
    assert(servo_tray_ready(2192) && servo_tray_ready(2168) &&
           !servo_tray_ready(2193) && !servo_tray_ready(2167));
    assert(servo_tray_start(2180,500));
    advance_hx(10);
    assert(hx.moves[2]==1);
    hx.moving=1; advance_hx(24);
    assert(!servo_tray_ready(2180));
    hx.moving=0; advance_hx(24);
    assert(servo_tray_ready(2180));
    hx.torque[2]=0; advance_hx(44);
    assert(!servo_tray_ready(2180));
    hx.torque[2]=1; advance_hx(44);
    assert(servo_tray_ready(2180));
    uint32_t save=now;
    now=hx.tray_stamp+50;
    mask=1;
    assert(servo_tray_ready(2180) && mask);
    mask=0; ++now;
    assert(!servo_tray_ready(2180) && !mask);
    now=save;
    hx.drop=1;advance_hx(32);
    assert(!servo_tray_ready(2180));
    hx.drop=0;advance_hx(44);
    assert(servo_tray_ready(2180));
    servo_rx_error();
    assert(!servo_tray_ready(2180));
    servo_tray_release();
    assert(servo_set_aux_position(2,2300,500,0));
    assert(!servo_tray_claim(2180));
    /* Cancel an owned mailbox before TX, then again between TX and
     * parsing its ACK. No old ACK can consume a new claimant's target. */
    reset_links(); memset(&hx,0,sizeof hx); hx.previous=io[6].starts;
    hx.torque[2]=1; hx.pos[2]=1200;
    advance_hx(32);
    assert(servo_tray_ready(1200));
    assert(servo_tray_claim(1800) && servo_tray_start(1800,500));
    servo_tray_release(); advance_hx(16);
    assert(!hx.moves[2] && servo_tray_ready(1200));
    assert(servo_tray_claim(1800) && servo_tray_start(1800,500));
    for(unsigned i=0;i<8 && !hx.moves[2];i++) servo_step();
    assert(hx.moves[2]==1);
    servo_tray_release();
    assert(!servo_tray_claim(2100) && !servo_set_aux_position(2,2100,500,0));
    assert(!servo_tray_ready(1800));
    servo_step();
    assert(!servo_tray_ready(1800));
    assert(servo_tray_claim(2100) && servo_tray_start(2100,500));
    advance_hx(32);
    assert(hx.moves[2]==2 && !servo_tray_ready(1800) && servo_tray_ready(2100));
    servo_tray_release();
    puts("PASS HX tray id2 torque/moving/pending/ACK/claim/timeout/restart age=50/51 ticks=12/13 cancel before TX and in-flight ACK");
}
