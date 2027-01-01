/* 10 us mechanical plant. The independent USART6 packet checks in
 * link62.h exercise the predicate including age, position and torque. */
static void tray_interlock_cases(void)
{
    for(unsigned early=0;early<2;early++) {
        unsigned reference=0;
        for(unsigned mode=0;mode<4;mode++) {
            setup(6,2,0);
            cmd.flags=(early ? ARM_ARCH_EARLY_DROP|ARM_TRANSFER_TRAY : 0) |
                      (mode ? ARM_ARCH_WAIT_TRAY:0);
            mock_tray_ok=mode==1;
            begin_arch();
            run_for(1);
            assert(lift.active && lift.arch_phase==ARCH_RISE);
            assert(mock_claimed==(mode!=0) && tray_trigger==(mode>1));
            if(mode>=2) {
                for(unsigned t=1;t<1900;t++) {
                    if(mode==3 && t==170) mock_tray_ok=1; /* ready before clearance */
                    run_for(1);
                    if(mode==2 && t>=900) {
                        assert(lift.arch_phase==ARCH_CRUISE && arch_ready(0));
                        assert(fabs(plant[0].p-138.)<.02 && g[0].target_mm==138.f);
                        assert(!log_a.first_down && !log_a.guard && !log_a.release);
                        assert(plant[0].fd==1 && !plant[0].fe);
                    }
                }
                if(mode==2) {
                    assert(arch_ready(1) && arch_ready(2));
                    mock_tray_ok=1;
                    run_for(1);
                    assert(lift.arch_phase==ARCH_LAND && log_a.release==1900);
                }
            }
            while(lift.active && now-origin<3500) run_for(1);
            assert(!lift.active && !mock_claimed && arch_ready(0) && !plant[0].fe);
            assert(!disable_z && fabs(plant[0].p-6.)<.08 && log_a.release);
            if(!mode) reference=log_a.first_down;
            else if(mode!=2) {
                assert(log_a.first_down==reference);
                assert(tray_trigger==(mode==3));
            }
            if(mode==2) assert(log_a.first_down>=1900 && log_a.first_down<1910);
            printf("WAIT_TRAY early=%u mode=%u writes=%u guard_ms=%u land_ms=%u first_down_ms=%u done_ms=%u\n",
                   early,mode,tray_trigger,log_a.guard,log_a.release,log_a.first_down,now-origin+1);
        }
    }
    for(unsigned k=0;k<5;k++) {
        setup(6,2,0);
        cmd.flags=ARM_ARCH_WAIT_TRAY|(k==0 ? ARM_ARCH_EARLY_DROP:0);
        mock_tray_ok=k<2;
        begin_arch();
        if(k==4) {
            assert(mock_claimed && !arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP,.axis=1}));
            assert(!mock_claimed && !tray_trigger && !pending && !reserved);
            continue;
        }
        run_for(1);
        if(k<2) {
            while(lift.active && now-origin<2500 && !(log_a.first_down &&
                  lift.arch_phase==(k ? ARCH_LAND:ARCH_GUARDED))) run_for(1);
            assert(lift.active && log_a.first_down);
            mock_tray_ok=0;
        } else {
            run_for(1499);
            assert(lift.arch_phase==ARCH_CRUISE && !log_a.first_down);
        }
        log_a.fault=1;
        uint32_t t=now;
        if(k==3) assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP,.axis=255}));
        while((lift.active || !plant[0].fe) && now-origin<9920) run_for(1);
        assert(!lift.active && !mock_claimed && plant[0].fe && !disable_z);
        if(k==2) assert(g[0].fault==ARM_FAULT_TIMEOUT && now-lift.finish>=8000U);
        if(k<2) assert(plant[0].stop-t<=12 && g[0].fault);
        if(k>=2) assert(!log_a.first_down && fabs(plant[0].p-138.)<.02);
        printf("WAIT_TRAY fault=%u FE=%u reaction_ms=%u\n",k,plant[0].fe,plant[0].stop-t);
    }
    puts("PASS WAIT_TRAY 8 transfer cases, no descent before release, timeout/STOP/guard/land/queued revocation 5/5");
}

static void backlash_configure(void)
{
    for(unsigned k=0;k<2;k++) {
        arm_cmd_t c={.cmd=ARM_CONFIG,.axis=5+k,.target={k ? 20 : 35}};
        assert(!arm_dispatch(&c));
    }
}

static void go_axis(uint8_t a,int32_t command,int32_t bias,int32_t extra)
{
    arm_cmd_t c={.cmd=ARM_SINGLE,.axis=a};
    c.target[a]=command;
    unsigned frames=plant[a].fd;
    assert(!arm_dispatch(&c));
    run_for(11);
    assert(g[a].state==ARM_STATE_MOVING);
    for(unsigned t=0;t<8000 && !arch_ready(a);t++) {
        if(profiles[a].phase==AXIS_STREAM) {
            assert(fabsf(axis_stream[a].curve.goal-(command+bias)/100.f)<.0001f);
            assert(g[a].trim_c==bias);
        }
        run_for(1);
    }
    int32_t ticks=arm_mm_to_tenths(a,command/100.f);
    int32_t observed=arm_mm_to_tenths(a,(float)plant[a].goal);
    assert(arch_ready(a) && !g[a].fault && !plant[a].fe && plant[a].fd==frames+1);
    assert(observed==ticks+extra && fabs(plant[a].p-plant[a].goal)<.08);
    assert(fabsf(g[a].target_mm-(command+bias)/100.f)<.0001f);
    printf("takeup axis=%u cmd=%d shift=%d FD=%d increment=%d dir=%d\n",a,command,bias,observed,extra,last_dir[a]);
}

static void backlash_cases(void)
{
    for(uint8_t a=1;a<3;a++) {
        setup(138,5,0);
        const int32_t mid=a==1?3000:9000, amt=a==1?20:35, ticks=a==1?18:11;
        const int32_t hi=mid+1200,lo=mid-1200;
        assert(!last_dir[a] && !g_r_backlash_deg && !g_x_backlash_mm);
        backlash_configure();
        /* Persistent symmetric flank model: +move holds +amt, -move holds -amt. */
        go_axis(a,mid,amt,ticks);
        assert(last_dir[a]==1);
        go_axis(a,hi,amt,ticks);
        assert(last_dir[a]==1);
        go_axis(a,mid,-amt,-ticks);
        assert(last_dir[a]==-1);
        /* Repeated logical goal retains flank without jump. */
        go_axis(a,mid,-amt,-ticks);
        /* Same-direction continuation step retains -amt (no under-travel). */
        go_axis(a,lo,-amt,-ticks);
        assert(last_dir[a]==-1);
        /* Small same-direction nudge moves in the correct (-) direction. */
        go_axis(a,lo-50,-amt,-ticks);
        assert(last_dir[a]==-1);
        /* Reversal switches cleanly to +amt. */
        go_axis(a,mid,amt,ticks);
        assert(last_dir[a]==1);
        /* Retracting to soft lower limit (including X=0.00 mm) clamps cleanly instead of BAD_PARAM. */
        int32_t lo_lim=(int32_t)roundf(g_cfg[a].min_mm*100);
        if(a==2) { setup(138,5,-165); backlash_configure(); }
        go_axis(a,lo_lim,0,0);
        assert(last_dir[a]==-1);
        /* Extending to soft upper limit clamps cleanly instead of BAD_PARAM. */
        int32_t hi_lim=(int32_t)roundf(g_max_mm[a]*100);
        if(a==2) { setup(138,5,345); backlash_configure(); }
        go_axis(a,hi_lim,0,0);
        assert(last_dir[a]==1);
        arm_cmd_t home={.cmd=ARM_SET_ZERO,.axis=a};
        assert(!arm_dispatch(&home));
        run_for(12);
        assert(!last_dir[a] && g[a].state==ARM_STATE_HOMING);
        arm_begin_home(a,0,now);
        assert(!last_dir[a]);
    }
    setup(138,5,0);
    backlash_configure();
    /* Witness threshold >= 0.25 mm/deg resists 2-count R settling bounce (0.067 deg). */
    witness(1,450); witness(1,470);
    assert(!last_dir[1]);
    witness(1,473);
    assert(last_dir[1]==1);
    witness(2,0); witness(2,-2); witness(2,-7);
    assert(!last_dir[2]);
    witness(2,-8);
    assert(last_dir[2]==-1);
    int32_t trim;
    g[2].zero_raw=INT32_MAX-1;
    assert(!arm_physical_goal(2,9000,INT32_MAX,&trim));
    g[2].zero_raw=0;
    for(unsigned param=5;param<=6;param++) {
        arm_cmd_t c={.cmd=ARM_CONFIG,.axis=param,.target={1}};
        for(unsigned k=0;k<12;k++) {
            if(k<3) reserved=1U<<k;
            else if(k<9) g[k%3].state=k<6 ? ARM_STATE_MOVING:ARM_STATE_HOMING;
            else if(k==9) lift.active=1;
            else if(k==10) axis_stop_pending=1;
            else consuming_stop=2;
            assert(arm_dispatch(&c)==BUSY);
            reserved=lift.active=axis_stop_pending=consuming_stop=0;
            g[k%3].state=ARM_STATE_READY;
        }
        assert(fabsf(g_x_backlash_mm-.2f)<1.e-6f && fabsf(g_r_backlash_deg-.35f)<1.e-6f);
    }
    for(unsigned i=5;i<8;i++) {
        arm_cmd_t c={.cmd=ARM_SINGLE,.axis=1,.flags=1U<<i};
        assert(arm_dispatch(&c)==BAD_PARAM);
    }
    assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP,.axis=0,.flags=32})==BAD_PARAM && arm_stop_pending(0));
    puts("PASS X/R backlash increments +/-18 +/-11, direction threshold, same goal, limits, home, CONFIG BUSY 24/24");
}

/* Check the interval after the UART4 ACK but before the arm task runs,
 * including stale per-axis mail and clamped travel-envelope tick bounds. */
static void travel_mail_cases(void)
{
    unsigned clamped=0;
    for(int i=0;i<=300;i++) {
        setup(120,0,90);
        mock_path_running=1;
        last_dir[1]=-1;
        arm_cmd_t cfg={.cmd=ARM_CONFIG,.axis=6,.target={i}};
        assert(arm_dispatch(&cfg)==ACK_OK);
        arm_cmd_t c={.cmd=ARM_SINGLE,.axis=1,.target={0,500-i,0}};
        int32_t phys=0;
        assert(arm_preview_goal(1,500-i,&phys));
        assert(arm_x_travel_goal(500-i,phys));
        if(phys<500) ++clamped;
        uint8_t rc=arm_dispatch(&c);
        assert(rc==ACK_OK && reserved==2);
        assert(arm_chassis_permitted() && !plant[1].fd && !plant[1].f6);
    }
    for(int group=0;group<2;group++) for(int k=0;k<6;k++) {
        setup(120,0,90);
        mail[1]=(arm_cmd_t){.cmd=ARM_HOME,.axis=1};
        mail[2]=(arm_cmd_t){.cmd=ARM_SINGLE,.axis=2,.target={-1,3000,400}};
        last_dir[1]=-1;
        g_x_backlash_mm=.15f;
        cmd.flags=ARM_ARCH_WAIT_TRAY;
        cmd.target[0]=13800;
        cmd.target[1]=k%3==0?484:k%3==1?485:501;
        mock_path_running=k<3;
        arm_cmd_t c={.cmd=ARM_SINGLE,.axis=1,.target={0,cmd.target[1],0}};
        uint8_t rc=group?submit_arch(&cmd):arm_dispatch(&c);
        if(k==2) {
            /* Logical X=5.01 mm while driving must still be rejected with BUSY. */
            assert(rc==BUSY && !reserved && !mock_claimed && arm_chassis_permitted());
        } else {
            assert(!rc && reserved==(group?7:2) && mock_claimed==group);
            assert(arm_chassis_permitted()==(k%3!=2));
            assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP,.axis=255}));
            assert(!pending && !reserved && !mock_claimed);
        }
    }
    printf("PASS travel mailbox ARCH/SINGLE 12/12 lattice=301 blocked=%u\n",clamped);
}
