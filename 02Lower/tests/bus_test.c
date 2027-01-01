/* Discrete UART events. Real owner, protocol, DMA parser, mailboxes and
 * preload FSM. 10 us time quantum, 8N1. No wall clock or serial I/O. */
#include "mock_bus.h"
static uint32_t us, tx_at, done_at, last_rx, sync_start, max_group;
static uint32_t bytes_us, slots_us, rpm_count[5], arm_count[8], sync_count;
static uint32_t prev_group, min_gap=UINT32_MAX, interval_max;
static uint8_t prev_tx, seen, in_arm;
static uint32_t sync_tc, guard_min=UINT32_MAX;
static uint32_t stat_time[8], pos_time[8], rpm_time[8], rpm_max, pos_max, stat_max, max_slip;
static uint8_t mixed, estop_mask, rolling_rl;
static uint8_t response[10], response_len;
static unsigned fast_turn,transactions,received_count,disable_z,sync_quiet,rpm_slot,arm_slot;
static uint32_t wire(unsigned len)
{
    const unsigned brr=(45000000U+MOTOR_BUS_UART_BAUDRATE/2U)/MOTOR_BUS_UART_BAUDRATE;
    return (len*10U*brr+44U)/45U;
}
static void tick(void)
{
    now=us/1000U;
    test_dwt.CYCCNT=us*180U;
    if (tx_at && us>=tx_at) {
        if (transfer.function==X42S_SYNC) sync_tc=us;
        motor_bus_x42s_uart_tx_complete();
        tx_at=0;
    }
    if (done_at && us>=done_at) {
        rx_write(response,response_len);
        ++received_count;
        if (response[1]==X42S_SYNC) {
            uint32_t group_us=us-sync_start;
            if (max_group<group_us) max_group=group_us;
            ++sync_count;
            assert(group_us<=6000);
        }
        last_rx=us;
        done_at=0;
    }
    service_bus();
    if (prev_tx!=tx_starts) {
        if (last_rx && us-last_rx<min_gap) min_gap=us-last_rx;
        assert(phase==BUS_TX && !tx_at && !done_at);
        prev_tx=tx_starts;
        if (sync_tc) {
            assert(us-sync_tc>=4000);
            if (us-sync_tc<guard_min) guard_min=us-sync_tc;
            sync_tc=0;
        }
        const uint8_t id=transfer.address, fn=transfer.function;
        ++transactions;
        if (id==5 && fn==X42S_ENABLE && sent_bytes[3]!=1) ++disable_z;
        if (estop && id>=1 && id<=4) {
            assert(fn!=X42S_VELOCITY);
            if (fn==X42S_STOP) {
                assert(sent_bytes[3]==X42S_EXECUTE_NOW);
                estop_mask|=(uint8_t)(1U<<(id-1U));
            }
        }
        unsigned len=fn==X42S_VELOCITY ? X42S_VELOCITY_SIZE :
                     (fn==X42S_SYNC || fn==0x0EU) ? 4U : fn==X42S_STOP ? 5U :
                     (fn==X42S_ENABLE || fn==X42S_SET_MODE) ? 6U:3U;
        tx_at=us+wire(len);
        response_len=motor_bus_reply_length(fn);
        memset(response,0,sizeof(response));
        response[0]=id; response[1]=fn; response[response_len-1]=0x6b;
        if (mixed && id<=7) {
            if (fn==X42S_READ_RPM) {
                if (rpm_time[id] && us-rpm_time[id]>rpm_max) rpm_max=us-rpm_time[id];
                rpm_time[id]=us;
            }
            if (fn==X42S_READ_POSITION) {
                if (id!=6 && pos_time[id] && us-pos_time[id]>pos_max) pos_max=us-pos_time[id];
                pos_time[id]=us;
            }
            if (fn==X42S_READ_STATUS && id<=4) {
                if (stat_time[id] && us-stat_time[id]>stat_max) stat_max=us-stat_time[id];
                stat_time[id]=us;
            }
        }
        if (fn==X42S_READ_STATUS) response[2]=3;
        else if (fn==X42S_READ_RPM) {
            assert(id<=4 && !in_arm);++rpm_count[id];
            if (id==3 && rolling_rl) response[4]=11;
        }
        else if (fn==X42S_VELOCITY || fn==X42S_SYNC || fn==X42S_STOP ||
                 fn==X42S_ENABLE || fn==X42S_SET_MODE || fn==0x0EU) response[2]=2;
        if (fn==X42S_VELOCITY && id==1) {
            if (seen) {
                const uint32_t period=us-prev_group;
                if (period>interval_max) interval_max=period;
                if (!mixed) assert(period==20000U);
                uint32_t interval=fast_turn ? 10000U:20000U;
                uint32_t err=period>interval?period-interval:interval-period;
                if (err>max_slip) max_slip=err;
            }
            seen=1; prev_group=sync_start=us;
        }
        if (fn==X42S_VELOCITY && id>=5) ++arm_count[id];
        /* Wheel ACK after 800 us from end of TX including remote turn,
         * shorter query and arm turnaround plus actual return wire. */
        const unsigned latency=fast_turn ? fast_turn+wire(response_len) :
                               transfer.chassis ? 800U : 435U+wire(response_len);
        done_at=tx_at+latency;
        unsigned charged=((done_at-us+9U)/10U)*10U+MOTOR_BUS_FRAME_GAP_US;
        slots_us+=charged;
        if(fn==X42S_SYNC) sync_quiet=MOTOR_BUS_SYNC_GUARD_US-((latency+9U)/10U)*10U-MOTOR_BUS_FRAME_GAP_US;
        if(fn==X42S_READ_RPM) rpm_slot+=charged;
        if(fn==X42S_VELOCITY && id>=5) arm_slot+=charged;
        bytes_us+=wire(len)+wire(response_len);
    }
    us+=10;
}
static void run_beat(void)
{
    uint32_t end=us+20000U;
    do tick(); while(us<end);
    now=us/1000U;
}
static void phase_sweep(void)
{
    unsigned count=0,peak=0;
    for (unsigned step=0;step<100;step++) {
        for (unsigned a=5;a<=7;a++) assert(motor_bus_arm_end(a,1)==HAL_OK);
        in_arm=0;
        run_beat();run_beat();
        while (us%1000!=step*10U) tick();
        now=us/1000U;
        in_arm=1;
        for (unsigned a=5;a<=7;a++) {
            assert(motor_bus_arm_begin(a)==HAL_OK);
            motor_bus_arm_poll_start(a,10,1);
        }
        run_beat();
        motor_bus_arm_monitor_current(5,1);
        /* Alternate simultaneous and deliberately colliding start phases.
         * Include the first beat of every simultaneous start. */
        unsigned dx=(step%3 ? 0U:2U),dr=(step%3 ? 0U:1U);
        for(unsigned i=0;i<12;i++) {
            bytes_us=slots_us=0; motor_bus_z_renew();
            for (unsigned a=5;a<=7;a++) {
                if ((a==6 && i<dx)||(a==7 && i<dr)) continue;
                assert(motor_bus_arm_feed(a,100,320)==HAL_OK);
            }
            run_beat();
            if (i>=dx && i>=dr) {
                if (slots_us>peak) peak=slots_us;
                if (slots_us>=8000) fprintf(stderr,"phase=%u beat=%u us=%u\n",step*10,i,slots_us);
                assert(slots_us<8000 && !query_timeout_count);
                ++count;
            }
        }
    }
    assert(peak<=(MOTOR_BUS_UART_BAUDRATE==512000U?7600:6700));
    printf("PASS 100 timer phases, %u simultaneous beats, peak_slot_us=%u\n",count,peak);
}

/* Simulate a full ten seconds of concurrently commanded chassis and arm.
 * No receive pre-fill. Count all 8N1 bytes in BOTH directions, transaction
 * slots including remote response plus RX idle, and the remaining locked
 * broadcast quiet time separately. The latter is not available headroom. */
static void mixed100(const int16_t *command,unsigned turnaround,unsigned stagger)
{
    const unsigned samples=1000;
    uint32_t peak=0,wire_peak=0,sum=0,wire_sum=0,reserve=0,rmax=0,arm_max=0;
    uint32_t frames0,acks0;
    mixed=1;seen=0;
    fast_turn=turnaround;
    sync_count=max_slip=max_group=rpm_max=pos_max=stat_max=interval_max=0U;
    memset(rpm_count,0,sizeof(rpm_count));
    memset(arm_count,0,sizeof(arm_count));
    memset(rpm_time,0,sizeof(rpm_time));
    memset(pos_time,0,sizeof(pos_time));
    memset(stat_time,0,sizeof(stat_time));
    assert(motor_bus_arm_begin(5)==HAL_OK && motor_bus_arm_begin(7)==HAL_OK);
    motor_bus_arm_poll_start(5,10,1);
    motor_bus_arm_poll_start(7,10,1);
    run_beat();
    motor_bus_rotation_floor(-9000,4000,7500);
    motor_bus_arm_monitor_current(5,1);
    /* Start the accounting window after any background poll clears. */
    const uint32_t idle_start=us;
    while(done_at || tx_at || !bus_gap_elapsed(now)) { tick(); assert(us-idle_start<10000U); }
    now=us/1000;
    frames0=transactions;acks0=received_count;
    for(unsigned i=0;i<samples;i++) {
        const uint32_t start=us;
        bytes_us=slots_us=sync_quiet=rpm_slot=arm_slot=0;
        motor_bus_chassis_set_velocity(command);
        if (!(i&1)) motor_bus_x42s_request_status(addresses[i/2%4]);
        if (i%10==3) motor_bus_x42s_request_position(6);
        motor_bus_z_renew();
        if (!(i&1)) assert(motor_bus_arm_feed(5,200,400)==HAL_OK);
        if ((i&1)==stagger) assert(motor_bus_arm_feed(7,220,500)==HAL_OK);
        do tick(); while(us-start<10000U);
        now=us/1000;
        if(slots_us>peak) peak=slots_us;
        if(bytes_us>wire_peak) wire_peak=bytes_us;
        if(slots_us+sync_quiet>reserve) reserve=slots_us+sync_quiet;
        if(rpm_slot>rmax) rmax=rpm_slot;
        if(arm_slot>arm_max) arm_max=arm_slot;
        sum+=slots_us;wire_sum+=bytes_us;
        assert(!arm_box[5].failed && !arm_box[7].failed && !transport_fault && !faulted);
        assert(sync_count==i+1);
        if(i>10) {
            for(unsigned id=1;id<=4;id++) assert(axis_cache[id].rpm_valid && now-axis_cache[id].rpm_ms<=60);
            assert(now-axis_cache[5].position_ms<45 && now-axis_cache[7].position_ms<45);
        }
    }
    printf("RUN100 baud=%u turn_us=%u phase_ms=%u SYNC=%u period_max_us=%u jitter_us=%u group_us=%u "
           "RPM=%u/%u/%u/%u rpm_slot_us=%u RZ=%u/%u rz_slot_us=%u rpm_gap_us=%u pos_gap_us=%u status_gap_us=%u "
           "wire_mean_pct=%.3f wire_peak_pct=%.3f slot_mean_pct=%.3f slot_peak_pct=%.3f reserved_peak_pct=%.3f "
           "TX=%u RX=%u miss=%u timeout=%u disable_z=%u guard_us=%u\n",
        MOTOR_BUS_UART_BAUDRATE,turnaround,stagger*10,sync_count,interval_max,max_slip,max_group,
        rpm_count[1],rpm_count[2],rpm_count[3],rpm_count[4],rmax,arm_count[7],arm_count[5],arm_max,
        rpm_max,pos_max,stat_max,wire_sum/(100.*samples),wire_peak/100.,sum/(100.*samples),peak/100.,
        reserve/100.,transactions-frames0,received_count-acks0,optional_ack_misses,query_timeout_count,disable_z,guard_min);
    fflush(stdout);
    assert(!disable_z && !query_timeout_count && !optional_ack_misses && guard_min>=4000);
    assert(sync_count==samples && arm_count[5]==samples/2 && arm_count[7]==samples/2);
    assert(rpm_max<=60000U && pos_max<45000U && stat_max<150000U && max_slip<=1000U);
    for(unsigned id=1;id<=4;id++) assert(rpm_count[id]==samples/4 && us-stat_time[id]<150000);
    assert(us-pos_time[6]<250000 && !tx_at && !done_at && transactions-frames0==received_count-acks0);
    assert(wire_sum<4500*samples && wire_peak<5500 && reserve<10000);
    assert(sum<5200*samples && peak<6200 && rpm_max<=40000U && !max_slip);
    mixed=seen=0;rotate_floor.valid=0;
    motor_bus_chassis_stop();
    motor_bus_arm_end(5,1);
    motor_bus_arm_end(7,1);
    run_beat();run_beat();
    assert(stopped);
    memset(arm_count,0,sizeof(arm_count));
    fast_turn=0;
}

int main(void)
{
    now=1000; us=1000000;
    tx_task_id=osThreadGetId();
    assert(motor_bus_x42s_transport_init()==HAL_OK);
    motor_bus_chassis_init();
    estop=1;
    run_beat();
    assert(estop_mask==15U && stopped && !ready && !motor_bus_chassis_moving());
    estop=0;
    for (unsigned k=0;k<8;k++) run_beat();
    assert(ready && stopped && !motor_bus_chassis_settling());
    puts("PASS startup estop before init, four FE ACKs and resumed initialization");
    memset(rpm_count,0,sizeof(rpm_count));
    const int16_t command[4]={321,-300,301,323};
    for(unsigned i=0;i<100;i++) {
        motor_bus_chassis_set_velocity(command);
        motor_bus_x42s_request_status(addresses[i%4]);
        run_beat();
    }
    for(unsigned i=1;i<=4;i++) assert(rpm_count[i]==50);
    assert(sync_count==100 && query_timeout_count==0 && optional_ack_misses==0);
    printf("PASS 100 wheel groups max_sync_us=%lu interval_us=%lu rpm=4x25Hz min_gap_us=%lu\n",
        (unsigned long)max_group,(unsigned long)interval_max,(unsigned long)min_gap);
    assert(min_gap>=MOTOR_BUS_FRAME_GAP_US);
    rolling_rl=1;
    motor_bus_chassis_stop();
    run_beat();run_beat();
    assert(stopped && phase==BUS_IDLE && motor_bus_chassis_settling());
    run_beat();run_beat();
    assert(motor_bus_chassis_settling());
    rolling_rl=0;run_beat();run_beat();
    assert(!motor_bus_chassis_settling());
    puts("PASS stop ACK alone cannot permit X extension while RL is still rolling");
    assert(guard_min>=4000U);
    for (unsigned k=0;k<4;k++) {
        seen=0; estop_mask=0;
        motor_bus_chassis_set_velocity(command);
        uint32_t t=us;
        do { tick(); assert(us-t<20000U); }
        while (!tx_at || transfer.function!=X42S_VELOCITY || transfer.address!=addresses[k]);
        estop=1; motor_bus_chassis_stop();
        run_beat(); run_beat();
        assert(stopped && estop_mask==15U && sync_count==100 && !motor_bus_chassis_moving());
        estop=0;
    }
    puts("PASS interrupt each wheel preload, immediate FE mask=0x0f, no subsequent sync");
    mixed=1; seen=0;
    memset(rpm_count,0,sizeof(rpm_count));
    sync_count=0;
    assert(motor_bus_arm_begin(5)==HAL_OK && motor_bus_arm_begin(7)==HAL_OK);
    motor_bus_arm_poll_start(5,10,1);
    motor_bus_arm_poll_start(7,10,1);
    run_beat();
    motor_bus_rotation_floor(-9000,4000,7500); /* all-zero encoder = 100 mm */
    motor_bus_arm_monitor_current(5,1);
    for(unsigned i=0;i<500;i++) {
        motor_bus_chassis_set_velocity(command);
        motor_bus_x42s_request_status(addresses[i%4]);
        if (!(i%10)) motor_bus_x42s_request_position(6);
        motor_bus_z_renew();
        assert(motor_bus_arm_feed(5,200,400)==HAL_OK);
        assert(motor_bus_arm_feed(7,220,500)==HAL_OK);
        run_beat();
    }
    printf("MIXED 500 groups sync=%u F6=%u/%u RPM=%u/%u/%u/%u peak_gap_us rpm=%u pos=%u status=%u jitter=%u broadcast_min=%u\n",
        sync_count,arm_count[5],arm_count[7],rpm_count[1],rpm_count[2],rpm_count[3],rpm_count[4],
        rpm_max,pos_max,stat_max,max_slip,guard_min);
    fflush(stdout);
    for (unsigned i=1;i<=4;i++) {
        assert(rpm_count[i]==250 && us-stat_time[i]<150000U);
    }
    assert(sync_count==500 && arm_count[5]==500 && arm_count[7]==500 && !query_timeout_count);
    assert(rpm_max<60000U && pos_max<45000U && stat_max<150000U && max_slip<=1000U);
    assert(us-pos_time[6]<250000U);
    mixed=seen=0; rotate_floor.valid=0;
    motor_bus_chassis_stop();
    motor_bus_arm_end(5,1);
    motor_bus_arm_end(7,1);
    run_beat();run_beat();
    assert(stopped);
    memset(arm_count,0,sizeof(arm_count));
    mixed100(command,50,0);
    mixed100(command,50,1);
    in_arm=1;
    for (unsigned a=5;a<=7;a++) {
        motion_blocked_mask|=1UL<<a;
        assert(motor_bus_arm_begin(a)==HAL_OK);
        assert(!address_motion_blocked(a));
        motor_bus_arm_poll_start(a,10,1);
    }
    run_beat();
    motor_bus_arm_monitor_current(5,1);
    unsigned worst=0, peak_wire=0;
    for(unsigned i=0;i<100;i++) {
        bytes_us=slots_us=0; motor_bus_z_renew();
        for(unsigned a=5;a<=7;a++) assert(motor_bus_arm_feed(a,(int16_t)(100+i),320)==HAL_OK);
        run_beat();
        if (slots_us>worst) worst=slots_us;
        if (bytes_us>peak_wire) peak_wire=bytes_us;
        assert(slots_us<8000 && !query_timeout_count);
    }
    assert(arm_count[5]==100 && arm_count[6]==100 && arm_count[7]==100);
    printf("PASS 3x100 F6 max_slot_us=%u max_wire_us=%u occupancy=%.2f%% timeout=0\n",worst,peak_wire,worst/200.f);
    phase_sweep();
    assert(!uart_dma_tx_error(1,0) && uart_dma_tx_error(1,1));
    motor_bus_x42s_uart_rx_error();tick();tick();
    assert(!tx_quarantined && !tx_error && !rx_restart_req);
    run_beat();run_beat();run_beat();
    for(unsigned a=5;a<=7;a++) assert(arm_box[a].failed && !arm_box[a].stops);
    motion_blocked_mask|=(1UL<<5)|(1UL<<7);motor_bus_arm_clear(5);
    assert(!address_motion_blocked(5) && address_motion_blocked(7));
    reject_abort=1; tx_quarantined=transport_fault=1;
    tick(); assert(tx_quarantined);
    reject_abort=0; run_beat();
    assert(!tx_quarantined && !transport_fault);
    puts("PASS FE on lease loss, per-axis unblock, RX/TX discrimination, bounded quarantine");
    return 0;
}
