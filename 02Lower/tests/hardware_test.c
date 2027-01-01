#include "mock_bus.h"
static unsigned safety_holds,invalid_disable;
static void reset_bus(void)
{
    now+=1000;
    test_dwt.CYCCNT=180000*now;
    memset(axis_cache,0,sizeof(axis_cache));
    memset(arm_box,0,sizeof(arm_box));
    memset(&arch_scan,0,sizeof(arch_scan));
    memset(&zb,0,sizeof(zb));
    memset(quiet,0,sizeof(quiet));
    memset(addr_offline_until_ms,0,sizeof(addr_offline_until_ms));
    memset(addr_timeout_count,0,sizeof(addr_timeout_count));
    memset(motion_fail_count,0,sizeof(motion_fail_count));
    memset(&transfer,0,sizeof(transfer));
    motion_blocked_mask=0;
    phase=BUS_IDLE;
    estop=transport_fault=tx_quarantined=rx_aborting=rx_restart_req=0;
    have_bus_end=have_tx_end=have_queued=0;
    z_flight=z_stop_tries=0;
    pending_position_mask=pending_status_mask=pending_homing_mask=0;
    next_control_ms=next_rpm_ms=next_query_ms=now;
    tx_error=tx_done=0; tx_task_id=osThreadGetId(); tx_queue=NULL;
    queue_used=0;
    assert(motor_bus_x42s_transport_init()==HAL_OK && arm_init());
    feedback_enabled=0;
    motor_bus_chassis_init();
    ready=stopped=1; init_pending=0;
    rx_frame_used=rx_tail=rx_head=0;
    assert(!mask);
}

static void pass_ms(void)
{
    ++now;
    test_dwt.CYCCNT+=180000;
    service_bus();
}

static void answer(uint8_t status,int drop)
{
    assert(phase==BUS_TX);
    unsigned a=sent_bytes[0],fn=sent_bytes[1];
    if(a==5 && fn==0xfe) ++safety_holds;
    if(a==5 && fn==0xf3 && sent_bytes[3]!=1) ++invalid_disable;
    unsigned n=motor_bus_reply_length((uint8_t)fn);
    assert(n>=4 && n<=8);
    uint8_t r[8]={(uint8_t)a,(uint8_t)fn,status};
    if(fn==0x36) position_reply(r,0);
    r[n-1]=0x6b;
    motor_bus_x42s_uart_tx_complete();
    if(!drop) rx_write(r,(uint16_t)n);
    service_bus();
}

static void z_init(unsigned mode,unsigned code)
{
    reset_bus();
    cache_store_status(5,3); /* pre-boot READY cannot satisfy step three */
    unsigned fe=safety_holds,clear=0,mode_set=0,en=0,stat=0;
    for(unsigned t=0;t<2700;t++) {
        if(!(t%10) && g[0].state==ARM_STATE_INIT) arm_init_poll(0,now);
        if(t<=2500) assert(!g[0].fault && !g[0].home_detail);
        service_bus();
        if(phase==BUS_TX) {
            assert(sent_bytes[0]==5);
            unsigned f=sent_bytes[1];
            if(f==0xe) {
                assert(clear>=en); ++clear;
                answer(mode==1 ? 0xe2:2,mode==2);
            } else if(f==0x46) {
                assert(clear==mode_set+1 && sent_bytes[2]==0x69 && sent_bytes[3]==0 && sent_bytes[4]==1);
                ++mode_set;
                answer(2,0);
            } else if(f==0xf3) {
                assert(mode_set==en+1 && sent_bytes[3]==1); ++en;
                answer(mode==3 ? 0xe2:2,mode==4);
            } else if(f==0x3a) {
                assert(clear && mode_set && en && g[0].state==ARM_STATE_INIT); ++stat;
                answer(mode==5 ? 0:mode==6 ? 9:mode==7 ? 8:3,mode==8);
            } else {
                assert(f==0x36 || f==0xfe);
                answer(2,0);
            }
        }
        if((g[0].state==ARM_STATE_READY && stat) || (g[0].fault && safety_holds>fe)) break;
        pass_ms();
    }
    robot_state_t s={0};
    arm_snapshot(&s,NULL);
    printf("Z init mode=%u clear=%u foc=%u en=%u status=%u code=%02x FE=%u\n",mode,clear,mode_set,en,stat,s.fault[0],safety_holds-fe);
    assert(s.fault[0]==code && ((uint8_t*)&s)[57]==code);
    if(code) assert(clear>1 && g[0].state==ARM_STATE_FAULT && !g[0].homed && safety_holds>fe);
    else assert(g[0].state==ARM_STATE_READY && !g[0].homed && clear && mode_set && en && stat && safety_holds==fe);
}

static void cold_start(void)
{
    reset_bus();
    unsigned ready_ms[3]={0},clears[3]={0},status[3]={0},enabled[3]={0},missed=0;
    for(unsigned t=0;t<800;t++) {
        if(t%10==0) arm_poll(now);
        for(unsigned i=0;i<3;i++) {
            assert(!g[i].home_detail && !g[i].fault);
            if(g[i].state==ARM_STATE_READY && !ready_ms[i]) ready_ms[i]=t;
        }
        service_bus();
        if(phase==BUS_TX) {
            unsigned i=sent_bytes[0]-5U,fn=sent_bytes[1];
            assert(i<3);
            if(fn==0x0e) ++clears[i];
            if(t<450) { ++missed; answer(0,1); }
            else if(fn==0x3a) {
                assert(enabled[i]);
                answer(++status[i]==1 ? 9:3,0);
            } else {
                if(fn==0x46) assert(sent_bytes[2]==0x69 && sent_bytes[3]==0 && sent_bytes[4]==1);
                if(fn==0xf3) { assert(sent_bytes[3]==1); ++enabled[i]; }
                answer(2,0);
            }
        }
        if(ready_ms[0] && ready_ms[1] && ready_ms[2]) break;
        pass_ms();
    }
    for(unsigned i=0;i<3;i++) {
        assert(ready_ms[i]>=550 && ready_ms[i]<800 && status[i]>=2 && enabled[i]>=2 && clears[i]>=3);
        assert(g[i].state==ARM_STATE_READY && !g[i].homed);
    }
    assert(missed>=3 && ARM_POSITION_POLL_MS==100U);
    printf("V6.1 cold 450ms first=0x09 dropped=%u Z/X/R_READY_ms=%u/%u/%u 0x81=0 idle=100ms\n",
        missed,ready_ms[0],ready_ms[1],ready_ms[2]);
}
static void missed_busy(void)
{
    for(unsigned test=0;test<4;test++) {
        reset_bus();
        g[1].state=ARM_STATE_READY;
        cache_store_position(6,0);
        cache_store_status(6,3); /* stale arrival cannot authorize stage 4 */
        arm_begin_home(1,0,now);
        uint32_t first=0,start=0;
        for(unsigned i=0;i<195;i++) {
            if(!(i%10) && (!start || now-start>=70)) arm_home_poll(1,now);
            if(g[1].fault || g[1].homing_stage==4) break;
            service_bus();
            if(phase==BUS_TX) {
                unsigned fn=sent_bytes[1];
                if(fn==0x9a) start=now;
                if(fn==0x3b && !first) first=now;
                answer(fn==0x3b ? (test==3 ? 8:0) : fn==0x3a ? (test==1 ? 3:1):2,0);
                if(test==0 && start && fn==0x36 && now-start>=70) cache_store_position(6,31);
            }
            pass_ms();
        }
        assert(first && first-start>=70 && !g[1].col_seen_busy);
        if(test<2) assert(g[1].homing_stage==4 && !g[1].fault);
        else if(test==2) assert(!g[1].fault && g[1].homing_stage==3);
        else assert(g[1].home_detail==0x86);
    }
    puts("V6.1 late X 3B >=70ms: displacement/arrived accepted, stale/failed rejected");
}
static void x_home(void)
{
    reset_bus();
    g[1].state=ARM_STATE_READY;
    arm_begin_home(1,0,now);
    uint32_t first=0,began=0;
    for(int i=0;i<180;i++) {
        if(!(i%10)) arm_home_poll(1,now);
        service_bus();
        if(phase==BUS_TX) {
            assert(sent_bytes[0]==6);
            unsigned f=sent_bytes[1];
            if(f==0x9a) began=now;
            if(f==0x3b && !first) first=now;
            answer(f==0x3b ? (now-began<60?4:0):2,0);
        }
        pass_ms();
    }
    printf("X first wire 3B +%u ms, busy observed=%d (60 ms simulated collision)\n",first-began,g[1].col_seen_busy);
    assert(began && first-began==20 && g[1].col_seen_busy && g[1].homing_stage==4);
}
static void hol(void)
{
    reset_bus();
    assert(motor_bus_x42s_clear_protection(6)==HAL_OK);
    motor_bus_begin_quiet(quiet+6,now,20);
    assert(!service_control_queue(now) && have_queued);
    assert(!motor_bus_x42s_request_position(5));
    service_bus();
    assert(phase==BUS_TX && sent_bytes[0]==5 && sent_bytes[1]==0x36 && have_queued);
    answer(2,0);
    for(int i=0;i<19;i++) pass_ms();
    assert(phase==BUS_IDLE && have_queued);
    pass_ms();
    assert(phase==BUS_TX && sent_bytes[0]==6 && !have_queued);
    answer(2,0);

    reset_bus();
    feedback_enabled=1;
    motor_bus_begin_quiet(quiet+1,now,20);
    motor_bus_chassis_set_velocity((int16_t[]){300,300,300,300});
    assert(!motor_bus_chassis_service(now) && group==GROUP_VELOCITY && !wheel);
    service_bus();
    assert(phase==BUS_TX && sent_bytes[1]==0x35 && sent_bytes[0]!=1 && !wheel);
    printf("HOL quiet X -> Z 36 immediately. Quiet FL -> wheel %u 35 immediately. Original cursor retained\n",sent_bytes[0]);
    answer(0,0);
    reset_bus();
    assert(motor_bus_x42s_enable(5,0,0)==HAL_ERROR);
    uint8_t unsafe[]={5,0xf3,0xab,0,0,0x6b};
    assert(!start_transfer(unsafe,6,REPLY_REQUIRED,0,NULL));
    uint8_t tiny[]={5,X42S_STOP,X42S_FRAME_END};
    assert(!start_transfer(tiny,3,REPLY_QUERY,0,NULL));
    assert(!start_transfer(NULL,1,REPLY_QUERY,0,NULL));
    unsafe[0]=0;
    assert(!start_transfer(unsafe,6,REPLY_REQUIRED,0,NULL));
    unsafe[0]=5; unsafe[3]=1; unsafe[5]=0;
    assert(!start_transfer(unsafe,6,REPLY_REQUIRED,0,NULL));
    assert(z_stop_tries==3);
    rx_restart_req=1; rx_retry_ms=now+500;
    unsigned start=now,last=0,min_gap=999999,tries=0;
    for(unsigned us=0;us<40000;us+=50) {
        now=start+us/1000;
        test_dwt.CYCCNT=180000U*start+180U*us;
        service_bus();
        if(phase==BUS_TX) {
            assert(sent_bytes[1]==0xfe);
            if(tries && us-last<min_gap) min_gap=us-last;
            ++tries; last=us;
            answer(2,1);
        }
        assert(z_stop_tries==3);
    }
    assert(tries>3 && tries<=20 && min_gap>=2000);
    printf("V6.1 RX restart FE count=%u/40ms min_gap_us=%u\n",tries,min_gap);
    rx_retry_ms=now;
    for(int k=0;k<20 && z_stop_tries;k++) {
        pass_ms();
        if(phase==BUS_TX) answer(2,0);
    }
    assert(!rx_restart_req && !z_stop_tries);
    puts("Z disable API rejected and translated to FE. RX restart preserves all three retries");
}

static void revoke_x(void)
{
    for(unsigned mode=0;mode<4;mode++) {
        reset_bus();
        g[1].state=ARM_STATE_HOMING;
        if(mode&1) assert(motor_bus_x42s_set_position(6,100,5,240,240,0,0)==HAL_OK);
        else assert(motor_bus_x42s_start_homing(6,2,0)==HAL_OK);
        motor_bus_begin_quiet(quiet+6,now,20);
        if(mode&2) assert(!service_control_queue(now) && have_queued);
        assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP,.axis=1})==ACK_OK);
        service_bus();
        assert(phase==BUS_TX && sent_bytes[0]==6 && sent_bytes[1]==0xfe);
        answer(2,0);
        assert(motor_bus_x42s_start_homing(6,2,0)!=HAL_OK);
        assert(motor_bus_x42s_set_position(6,100,5,240,240,0,0)!=HAL_OK);
        for(int i=0;i<25;i++) { pass_ms(); assert(phase==BUS_IDLE); }
        assert(!have_queued);
        arm_poll(now);
        assert(g[1].state==ARM_STATE_FAULT);
    }
    puts("X STOP revoked queued 9A/FD and blocked interrupted submissions 4/4");
}

static void configs(void)
{
    reset_bus();
    diag_t d={0};
    arm_snapshot(NULL,&d);
    assert(d.z_max_cmm==14470 && d.x_max_cmm==7740 && d.r_safe_z_cmm==10000);
    arm_cmd_t c={.cmd=ARM_CONFIG,.axis=3,.target={12653}};
    g[0].state=ARM_STATE_MOVING;
    assert(!arm_dispatch(&c));
    arm_snapshot(NULL,&d);
    assert(d.r_safe_z_cmm==12653);
    g[2].state=ARM_STATE_MOVING;
    assert(arm_dispatch(&c)==BUSY);
    for(unsigned which=3;which<=4;which++) {
        arm_cmd_t change={.cmd=ARM_CONFIG,.axis=which,.target={which==3?14000:0}};
        for(unsigned k=0;k<6;k++) {
            g[2].state=k==0?ARM_STATE_MOVING:k==1?ARM_STATE_HOMING:ARM_STATE_READY;
            lift.active=k==2;
            lift.guard_cmm=12653;
            reserved=k>=3?1U<<(k-3):0;
            assert(arm_dispatch(&change)==BUSY && lift.guard_cmm==12653);
            assert(r_precision==ARM_PRECISION_DROP && fabsf(g_r_safe_z_mm-126.53f)<1.e-4f);
        }
        reserved=0;
    }
    puts("V6.1 CONFIG 3/4 BUSY 12/12 R moving/homing, active lift, reserved Z/X/R");
    g[0].state=ARM_STATE_READY; g[0].homed=1; g[0].zero_raw=-4500;
    c.axis=1;
    assert(arm_dispatch(&c)==BAD_STATE && g[0].zero_raw==-4500);
    g[0].homed=0;
    assert(!arm_dispatch(&c) && g[0].zero_raw==-4500);
    puts("defaults 14470/7740/10000, hot R_SAFE_Z echo on Z motion, R busy interlock, Z_MAX refusal PASS");
}
int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    const int codes[]={0,0x81,0x81,0x83,0x83,0x93,0x94,0x92,0x87};
    for(int i=0;i<9;i++) z_init(i,codes[i]);
    cold_start(); x_home(); missed_busy(); revoke_x(); hol(); configs();
    assert(safety_holds>=9 && invalid_disable==0 && mask==0);
    return 0;
}
