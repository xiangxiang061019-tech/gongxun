/* Adapted R5.14 physical replay with V6 dispatch and X42S wire frames. */
#include "mock_bus.h"
static unsigned peak_us,disable_z;
static uint8_t arch_active(void)
{
    robot_state_t state={0};
    arm_snapshot(&state,NULL);
    return (state.sys_flags&R1_ARCH)?64:0;
}
static int submit_arch(const arm_lift_cmd_t *c)
{
    arm_cmd_t wire={.cmd=ARM_ARCH,.flags=c->flags,.gate=c->z_gate_cmm,.cruise=c->z_cruise_cmm,
        .r_win=c->z_drop_r_window_cdeg,.x_win=c->z_drop_x_window_cmm,.margin=c->z_vertical_margin_cmm,
        .tray_pos=c->tray_pos,.tray_spd=c->tray_speed};
    for(int i=0;i<3;i++) {
        wire.target[i]=c->target[i]; wire.rate[i][0]=c->speed[i]; wire.rate[i][1]=c->accel[i];
    }
    return arm_dispatch(&wire);
}
typedef struct {
    double p,v,command,ramp,goal,bias,lim;
    unsigned f6,fd,fe,last,stop;
    uint8_t locked;
} motor_t;
static motor_t plant[3];
static unsigned injected;
static unsigned sag,saw_cruise,pulse_ma,pulse_count,trip_sample,fast_reads,fast_gap,fast_last;
static uint32_t clock_us,rx_due,tx_due,origin;
static uint8_t reply[10],reply_n,previous_tx,freeze,excess,drop_z,unattended;
static arm_lift_cmd_t cmd;
static FILE *out,*trace;
static struct {
    uint32_t slots[500],bits[500],nf6[500],max_slot,max_bits,triple,release,guard;
    uint32_t x_gate,r_gate,z_done,first_down,fd_down,join,join_gap,arrived[3],early;
    unsigned x_seen,late,scenario,test,fault,err,held,after_gate,guard_samples,peak_at;
    double min_z,min_gap,start[3];
} log_a;

static uint32_t wire_time(uint32_t n) { return (n*10000000U+MOTOR_BUS_UART_BAUDRATE-1U)/MOTOR_BUS_UART_BAUDRATE; }

static void setup(float z,float x,float r)
{
    memset(&log_a,0,sizeof(log_a));
    log_a.min_z=log_a.min_gap=1000.;
    now=origin=2000;
    memset(plant,0,sizeof(plant));
    memset(axis_cache,0,sizeof(axis_cache));
    memset(arm_box,0,sizeof(arm_box));
    memset(&zb,0,sizeof(zb));
    memset(&arch_scan,0,sizeof(arch_scan));
    memset(&rotate_floor,0,sizeof(rotate_floor));
    mock_loaded=mock_path_running=mock_tray_ok=mock_claimed=0;
    memset(quiet,0,sizeof(quiet));
    memset(addr_offline_until_ms,0,sizeof(addr_offline_until_ms));
    memset(addr_timeout_count,0,sizeof(addr_timeout_count));
    memset(motion_fail_count,0,sizeof(motion_fail_count));
    memset(&transfer,0,sizeof(transfer));
    rx_due=tx_due=0; clock_us=origin*1000U;
    phase=BUS_IDLE; estop=transport_fault=transport_fault_reported=tx_quarantined=0;
    rx_aborting=rx_abort_done=rx_retry_ms=0;
    have_bus_end=have_tx_end=have_queued=0;
    z_flight=z_stop_tries=0;
    pending_position_mask=pending_status_mask=pending_homing_mask=0;
    next_control_ms=next_rpm_ms=next_query_ms=now;
    tx_error=tx_done=rx_restart_req=0;
    tx_task_id=osThreadGetId(); tx_queue=NULL;
    queue_used=0;
    assert(motor_bus_x42s_transport_init()==HAL_OK && arm_init());
    feedback_enabled=0;
    motor_bus_chassis_init();
    ready=stopped=1; init_pending=0;
    rx_frame_used=rx_tail=rx_head=0;
    freeze=excess=drop_z=unattended=injected=0;
    sag=saw_cruise=pulse_ma=pulse_count=trip_sample=fast_reads=fast_gap=fast_last=0;
    previous_tx=tx_starts; tray_trigger=0;
    plant[0].p=z;plant[1].p=x;plant[2].p=r;
    log_a.start[0]=z;log_a.start[1]=x;log_a.start[2]=r;
    plant[0].bias=-1.2;plant[1].bias=-.55;plant[2].bias=-.65;
    for (unsigned i=0;i<3;i++) {
        g[i].homed=1;g[i].flags=ARM_FLAG_MOTOR_OK|ARM_FLAG_HOMED;
        g[i].state=ARM_STATE_READY;
        g[i].pos_mm=g[i].target_mm=(float)plant[i].p;
        g[i].pos_tenths=arm_mm_to_tenths(i,g[i].pos_mm);
        g[i].next_pos_ms=now+ARM_POSITION_POLL_MS;
        cache_store_position(5+i,g[i].pos_tenths);
        cache_store_status(5+i,3U);
    }
    cmd=(arm_lift_cmd_t){.flags=7,.z_gate_cmm=8500,.z_cruise_cmm=13800,
        .z_drop_r_window_cdeg=1800,.z_drop_x_window_cmm=1200,.z_vertical_margin_cmm=3000,
        .target={600,7200,12000},.speed={4200,3200,5000},.accel={1400,800,1200},
        .tray_pos=2180,.tray_speed=500};
    assert(g_r_safe_z_mm==100.f);
}

static void on_frame(const uint8_t *p)
{
    unsigned id=p[0],fn=p[1];
    if(id==5 && fn==0xf3 && !p[3]) ++disable_z;
    assert(id>=5 && id<=7);
    unsigned a=id-5;
    if(!a && arch_scan.active && arm_box[5].poll_ms==4 && (fn==0x36 || fn==0x3a)) {
        if(fast_reads && now-fast_last>fast_gap) fast_gap=now-fast_last;
        fast_last=now; ++fast_reads;
    }
    motor_t *m=plant+a;
    double pitch=g_mpr[a];
    memset(reply,0,sizeof(reply));
    reply_n=motor_bus_reply_length(fn);
    assert(reply_n>=4 && reply_n<=8);
    reply[0]=(uint8_t)id;reply[1]=(uint8_t)fn;reply[2]=2;reply[reply_n-1]=0x6b;
    unsigned n=fn==0xf6 ? 9 : fn==0xfd ? 16 : fn==0xfe ? 5 : 3;
    assert(p[n-1]==0x6b);
    tx_due=clock_us+wire_time(n);
    rx_due=tx_due+435U+wire_time(reply_n);
    unsigned beat=(clock_us-origin*1000U)/20000U;
    assert(beat<500);
    log_a.slots[beat]+=((rx_due-clock_us+9U)/10U)*10U+MOTOR_BUS_FRAME_GAP_US;
    log_a.bits[beat]+=wire_time(n)+wire_time(reply_n);
    if (fn==0x36) {
        position_reply(reply,arm_mm_to_tenths(a,(float)m->p));
        if (!a && drop_z) reply_n=0;
    } else if (fn==0x3a) {
        reply[2]=(uint8_t)(1U|((m->locked && fabs(m->p-m->goal)<.04 && fabs(m->v)<1.) ? 2U:0U));
        if(!a && injected==13) reply[2]=0;
        if(!a && injected==14) reply[2]=9;
    } else if (fn==0x27) {
        assert(!a);
        unsigned ma=injected==9 ? (544U+ARM_Z_CRASH_DELTA_MA) : excess ? ARM_Z_CRASH_CURRENT_MA : 544U;
        if(pulse_ma) {
            ma=300;
            if(now-origin>=102 && pulse_count<3) {
                if(!pulse_count) assert(fabsf(axis_stream[0].cruise_ma-300.f)<.001f);
                ++pulse_count;
                ma=pulse_ma;
                trip_sample=now;
            }
        }
        reply[2]=(uint8_t)(ma>>8); reply[3]=(uint8_t)ma;
        if(injected==10) reply_n=0;
    } else if (fn==0xf6) {
        axis_stream_t *s=axis_stream+a;
        assert(!m->fe && !p[7] && u16be(p+5)>0);
        log_a.nf6[beat]|=1U<<a;
        if (m->f6 && !m->locked && !log_a.fault) {
            unsigned gap=now-m->last;
            if (!a && log_a.first_down && gap>log_a.join_gap) log_a.join_gap=gap;
            assert(gap<=25U);
        }
        m->locked=0;++m->f6;m->last=now;
        m->command=(p[2]?-1.:1.)*u16be(p+5)*pitch/600.*g_cfg[a].dir_sign;
        m->ramp=u16be(p+3)*pitch/60.;
        float cap=arm_speed_envelope(g[a].pos_mm,g[a].target_mm,g_cfg[a].min_mm,g_max_mm[a],
                                     s->curve.dir,s->a_max);
        assert(fabs(m->command)<=s->v_max+.0001 && fabs(m->command)<=cap+.0001);
        assert(m->ramp<=s->a_max+.0001);
        if (!a && lift.arch_phase>=ARCH_GUARDED && m->command<0 && !log_a.first_down) log_a.first_down=now-origin;
        if (a==2) assert(plant[0].p>=g_r_safe_z_mm && g[0].target_mm>=g_r_safe_z_mm);
    } else if (fn==0xfd) {
        assert(!m->fe && p[13]==1U && !p[14]);
        if (m->f6 && !m->locked && !log_a.fault) assert(now-m->last<=25U);
        ++m->fd;
        m->locked=1; m->goal=arm_tenths_to_mm(a,goal(p));
        if(!a && sag && lift.arch_phase==ARCH_RISE) m->goal-=.15;
        if (!a && log_a.first_down) {
            log_a.fd_down++;
            if (!log_a.release) assert(m->goal>=lift.guard_cmm*.01);
        }
        assert(m->goal>=g_cfg[a].min_mm && m->goal<=g_max_mm[a]);
        m->ramp=u16be(p+3)*pitch/60.;
        m->lim=u16be(p+7)*pitch/600.;
    } else {
        assert(fn==0xfe);
        if (!m->fe) m->stop=now;
        ++m->fe;
        m->v=m->command=0; m->goal=m->p; m->locked=1;
    }
}

static void motion_step(void)
{
    now=clock_us/1000U;
    uint32_t ms=now-origin;
    test_dwt.CYCCNT=clock_us*180U;
    for (unsigned a=0;a<3;a++) {
        motor_t *m=plant+a;
        if (!a && freeze) continue;
        if (m->locked) {
            if (log_a.late && a==log_a.late && ms<log_a.held) {
                m->v=0;
                continue;
            }
            double rem=m->goal-m->p;
            m->command=copysign(fmin(m->lim,sqrt(2*m->ramp*fabs(rem))),rem);
        }
        double v0=m->v;
        m->v+=fmin(.00001*m->ramp,fmax(-.00001*m->ramp,m->command-m->v));
        double dp=.000005*(v0+m->v);
        if (!m->locked && m->f6) dp+=.00001*m->bias;
        if (m->locked && fabs(m->goal-m->p)<=fabs(dp)+.000001) {m->p=m->goal;m->v=0;}
        else m->p+=dp;
    }
    if (tx_due && clock_us>=tx_due) {motor_bus_x42s_uart_tx_complete();tx_due=0;}
    if (rx_due && clock_us>=rx_due) {if (reply_n) rx_write(reply,reply_n);rx_due=0;}
    if (clock_us%10000U==0 && !unattended) {
        int32_t raw[3]={0};
        uint32_t age=0;
        uint8_t hot=1;
        for (unsigned i=0;i<3;i++)
            hot&=motor_bus_x42s_get_position(5+i,raw+i,&age) && age<=45;
        int trigger=hot && lift.arch_phase==ARCH_CRUISE && (cmd.flags&4) &&
                    arch_window(1,raw[1],cmd.z_drop_x_window_cmm) &&
                    arch_window(2,raw[2],cmd.z_drop_r_window_cdeg);
        arm_poll(now);
        if(sag && lift.arch_phase==ARCH_CRUISE) {
            assert(fabs(plant[0].p-137.85)<.02 && z_encoder_at_height(raw[0],lift.guard_cmm));
            if(!saw_cruise) saw_cruise=ms;
        }
        if (!log_a.fault) {
            for (unsigned i=0;i<3;i++) {
                if (g[i].fault) {
                    fprintf(stderr,"case %u @%u axis %u fault=%u detail=%u phase=%d pos=%.5f target=%.4f v=%.3f peak=%.3f\n",
                        log_a.scenario,ms,i,g[i].fault,g[i].profile_fault_detail,lift.arch_phase,
                        plant[i].p,g[i].target_mm,plant[i].v,axis_stream[i].max_follow);
                    assert(0);
                }
                if (i && arch_ready(i) && !log_a.arrived[i]) log_a.arrived[i]=ms;
            }
            assert((arch_active()&64U)==(lift.active ? 64U:0U));
            if (!log_a.after_gate && (lift.launched&4U)) {
                log_a.r_gate=ms; log_a.after_gate=1;
                assert(z_encoder_at_height(raw[0],cmd.z_gate_cmm));
                assert(z_encoder_at_rotation_height(raw[0]));
                if(!(cmd.flags&ARM_ARCH_WAIT_TRAY)) assert(tray_trigger==(cmd.flags&1));
            }
            if ((lift.launched&2U) && !log_a.x_seen) {
                log_a.x_gate=ms;
                log_a.x_seen=1;
                if (!(lift.launched&4U)) {
                    assert(cmd.target[1]<log_a.start[1]*100.);
                    assert(plant[0].p>=log_a.start[0]+ARM_LIFT_CLEAR_MM-.01);
                    assert(arch_shrink_clear(raw[0]));
                }
            }
            if (lift.active && !(lift.launched&4U)) {
                if(!(cmd.flags&ARM_ARCH_WAIT_TRAY)) assert(!tray_trigger);
                if (hot) assert(!z_encoder_at_height(raw[0],cmd.z_gate_cmm) ||
                                !z_encoder_at_rotation_height(raw[0]));
            }
            if (lift.arch_phase==ARCH_GUARDED && !log_a.guard) {
                log_a.guard=ms;
                assert((cmd.flags&4) && arch_window(1,raw[1],cmd.z_drop_x_window_cmm) &&
                       arch_window(2,raw[2],cmd.z_drop_r_window_cdeg));
            }
            if (trigger && log_a.test && lift.launched==7) {
                if (cmd.z_cruise_cmm<=fmax(round(g_r_safe_z_mm*100.),cmd.target[0]+cmd.z_vertical_margin_cmm))
                    assert(lift.arch_phase!=ARCH_GUARDED && (!log_a.first_down || log_a.release));
                else assert(lift.arch_phase>=ARCH_GUARDED);
            }
            if (lift.arch_phase==ARCH_LAND && !log_a.release) {
                log_a.release=ms;
                log_a.join=axis_stream[0].extension!=NULL;
                assert(arch_ready(1) && arch_ready(2));
            }
            if (trace && log_a.test) fprintf(trace,"%u,%u,%u,%u,%.6f,%.6f,%.6f,%.6f,%.6f,%u,%u,%u,%u\n",
                log_a.scenario,cmd.flags,ms,lift.arch_phase,plant[0].p,plant[1].p,plant[2].p,
                plant[0].v,g[0].target_mm,arch_ready(1),arch_ready(2),arch_active(),plant[0].fd);
        }
    }
    if (!log_a.fault && log_a.after_gate && !log_a.release) {
        double min_safe=fmax(g_r_safe_z_mm,.01*(cmd.target[0]+cmd.z_vertical_margin_cmm));
        if (lift.arch_phase>=ARCH_CRUISE && cmd.target[0]<cmd.z_cruise_cmm) {
            ++log_a.guard_samples;
            assert(plant[0].p>=min_safe-.00001 && g[0].target_mm>=min_safe-.00001);
            log_a.min_z=fmin(log_a.min_z,plant[0].p);
            log_a.min_gap=fmin(log_a.min_gap,plant[0].p-min_safe);
        }
        assert(plant[0].p>=g_r_safe_z_mm-.00001);
    }
    service_bus();
    if (previous_tx!=tx_starts) {
        previous_tx=tx_starts;assert(!tx_due && !rx_due);
        on_frame(sent_bytes);
    }
    clock_us+=10;
}
static void run_for(unsigned ms)
{
    for(unsigned n=0;n<ms*100U;n++) motion_step();
}
static void begin_arch(void)
{
    assert(submit_arch(&cmd)==0);
    assert(arm_is_busy());
    assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_SINGLE,.axis=1})==BUSY);
}
static unsigned cycle(unsigned scenario,unsigned normal)
{
    log_a.scenario=scenario;log_a.test=normal;
    begin_arch();
    unsigned ms;
    for (ms=0;ms<6500;ms++) {
        run_for(1);
        if (!lift.active && arch_ready(0)) break;
    }
    if (ms>=6500)
        fprintf(stderr,"timeout %u phase=%d mask=%u state %u/%u/%u pos %.4f/%.4f/%.4f\n",
            scenario,lift.arch_phase,lift.launched,g[0].state,g[1].state,g[2].state,
            plant[0].p,plant[1].p,plant[2].p);
    assert(ms<6500 && !arm_is_busy() && !(arch_active()&64));
    if (!log_a.guard_samples) log_a.min_z=log_a.min_gap=-1;
    assert(log_a.after_gate && tray_trigger==(cmd.flags&1));
    for (unsigned i=0;i<3;i++) {
        assert(arch_ready(i) && !plant[i].fe && plant[i].fd);
        assert(fabs(plant[i].p-.01*cmd.target[i])<.08);
    }
    for (unsigned b=0;b<=(ms/20);b++) {
        if (log_a.slots[b]>log_a.max_slot) {log_a.max_slot=log_a.slots[b];log_a.peak_at=b*20;}
        if (log_a.bits[b]>log_a.max_bits) log_a.max_bits=log_a.bits[b];
        if (log_a.nf6[b]==7) ++log_a.triple;
    }
    if(peak_us<log_a.max_slot) peak_us=log_a.max_slot;
    unsigned overlap=log_a.guard ? log_a.release-log_a.guard:0;
    printf("case=%u flags=%u gates=%u/%u drop=%u first=%u arrived=%u/%u release=%u overlap=%u end=%u joined=%u gap=%u lock=%u minZ=%.3f slots=%u@%u wire=%u triple=%u\n",
           scenario,cmd.flags,log_a.x_gate,log_a.r_gate,log_a.guard,log_a.first_down,
           log_a.arrived[1],log_a.arrived[2],log_a.release,overlap,ms,log_a.join,log_a.join_gap,log_a.fd_down,
           log_a.min_z,log_a.max_slot,log_a.peak_at,log_a.max_bits,log_a.triple);
    if (out) {
        fprintf(out,"%u,%u,%u,%u,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.4f,%.4f,%u,%u,%u,%u,%u,%u,",
        scenario,cmd.flags,cmd.z_gate_cmm,cmd.z_cruise_cmm,cmd.target[0],cmd.target[1],cmd.target[2],
        cmd.z_vertical_margin_cmm,log_a.x_gate,log_a.r_gate,log_a.guard,log_a.first_down,
        log_a.arrived[1],log_a.arrived[2],log_a.release,overlap,log_a.min_z,log_a.min_gap,
        log_a.join,log_a.join_gap,log_a.fd_down,log_a.max_slot,log_a.max_bits,ms);
        fprintf(out,"%.3f,%.3f,%.3f,%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
            log_a.start[0],log_a.start[1],log_a.start[2],(int)roundf(g_r_safe_z_mm*100.f),
            cmd.z_drop_r_window_cdeg,cmd.z_drop_x_window_cmm,cmd.speed[0],cmd.accel[0],
            cmd.speed[1],cmd.accel[1],cmd.speed[2],cmd.accel[2],cmd.tray_pos,cmd.tray_speed,
            log_a.late,log_a.held,log_a.triple,log_a.guard_samples,log_a.peak_at);
    }
    return ms;
}

static void aborts(void)
{
    /* 0 ArmTask starvation, 1 lost Z feedback, 2 physical obstruction,
     * 3 overcurrent, 4 estop, 5..7 per-axis STOP, 8 horizontal stall,
     * 9 displacement after release, 10 post-FD collision. */
    for (unsigned k=0;k<11;k++) {
        setup(6,2,0);
        begin_arch();
        unsigned ms=0;
        while (ms++<2600 && (!log_a.first_down || ms<log_a.first_down+60 ||
              (k==9 && (!log_a.release || ms<log_a.release+60)) ||
              (k==10 && !log_a.fd_down))) run_for(1);
        assert(ms<2600 && lift.active && (arch_active()&64U));
        uint32_t t=now, last=plant[0].last;
        log_a.fault=k+1;
        switch(k) {
        case 0: unattended=1;break;
        case 1: drop_z=1;break;
        case 2: freeze=1;break;
        case 3: excess=1;break;
        case 4: estop=1; arm_latch_estop();break;
        case 8: r_inhibit(7);break;
        case 9:
            plant[1].goal=plant[1].p+=2.;
            cache_store_position(6,arm_mm_to_tenths(1,(float)plant[1].p));break;
        case 10: excess=1;break;
        default: assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP,.axis=k-5U}));break;
        }
        run_for(160);
        printf("fault=%u inject_ms=%u FE_ms=%u from_last_ms=%u detail=%u\n",
            k,t-origin,plant[0].stop-t,plant[0].stop-last,g[0].profile_fault_detail);
        assert(plant[0].fe && plant[0].stop>=t && plant[0].stop-t<100);
        if (!k) {
            assert(plant[0].stop-last<=47U);
            unattended=0;run_for(30);
        }
        if (k==2) assert(g[0].profile_fault_detail==ARM_PROFILE_FOLLOW);
        if (k==3 || k==10) assert(g[0].profile_fault_detail==ARM_PROFILE_CURRENT);
        if (k>=4 && k<=9) assert(plant[0].stop-t<=15);
        assert(!lift.active && !(arch_active()&64));
        assert(!plant[0].command);
    }
}

static void hold_faults(void)
{
    /* Cruise and a late X holding the guarded prefix are both FD states,
     * with no outstanding Z feed. Each must still have an independent FE. */
    for (unsigned k=0;k<5;k++) {
        setup(6,2,0);
        cmd.z_cruise_cmm=11000;
        cmd.target[0]=7000;
        if (k==4) {log_a.late=1;log_a.held=3000;}
        begin_arch();
        unsigned t=0;
        while (++t<2800 && !(arch_ready(0) && lift.active &&
                lift.arch_phase==(k==4 ? ARCH_GUARDED:ARCH_CRUISE))) run_for(1);
        assert(t<2800 && !(arch_ready(1) && arch_ready(2)) && !arm_box[5].watch);
        log_a.fault=12+k;
        unsigned inject=now;
        if (k==0 || k==4) drop_z=1;
        if (k==1) {
            /* Below the 100 mm landing floor. This is an
             * injected encoder fault, not a commanded descent. */
            plant[0].goal=plant[0].p=99.;
            cache_store_position(5,arm_mm_to_tenths(0,99.f));
        }
        if (k==2) { estop=1; arm_latch_estop(); }
        if (k==3) cache_store_status(5,8U);
        run_for(140);
        printf("hold_fault=%u FE_ms=%u fault=%u detail=%u\n",k,
            plant[0].stop-inject,g[0].fault,g[0].profile_fault_detail);
        assert(plant[0].fe && plant[0].stop>=inject && !lift.active && !arch_scan.active);
        assert(plant[0].stop-inject<=((k==0 || k==4) ? 58U:15U));
        assert(!log_a.release && !plant[0].command);
        if (k==0 || k==4) assert(g[0].profile_fault_detail==ARM_PROFILE_POS_STALE);
        if (k==1) assert(g[0].fault==ARM_FAULT_LIMIT);
        if (k==3) assert(g[0].profile_fault_detail==ARM_PROFILE_MF_STALL_PROT);
    }
}
static void sweep_arch(void)
{
    unsigned n=0,joined=0,guarded=0,peak=0,triples=0;
    for (unsigned start=0;start<3;start++)
    for (unsigned rot=0;rot<4;rot++)
    for (unsigned margin=0;margin<3;margin++)
    for (unsigned fast=0;fast<2;fast++)
    for (unsigned shrink=0;shrink<2;shrink++) {
        setup((float[]){6,79,132.03f}[start],shrink ? 66:3,0);
        cmd.flags=4+fast*2;
        cmd.z_cruise_cmm=13203;
        cmd.z_gate_cmm=(uint16_t[]){7500,8903,10108}[margin];
        cmd.z_vertical_margin_cmm=(uint16_t[]){1000,1200,3000}[margin];
        cmd.target[0]=(int[]){7900,1200,600}[margin];
        cmd.target[1]=shrink ? 300:6600;
        cmd.target[2]=(int[]){-18000,4500,-9000,16500}[rot];
        if (rot==2) {cmd.speed[0]=2200;cmd.accel[0]=900;}
        if (rot==1) {cmd.z_drop_x_window_cmm=410;cmd.z_drop_r_window_cdeg=810;}
        if (rot==3) {cmd.speed[0]=6000;cmd.accel[0]=1500;}
        cycle(100+n++,0);
        guarded+=!!log_a.guard;
        joined+=log_a.join;
        triples+=log_a.triple;
        assert(!arch_scan.active);
        if (peak<log_a.max_slot) peak=log_a.max_slot;
    }
    printf("sweep=%u guarded=%u joined=%u triple_beats=%u max_slot_us=%u\n",
        n,guarded,joined,triples,peak);
    assert(n==144 && guarded==144 && joined==144 && triples>500 && peak<8000);
}

static void select_profiles(void)
{
    for(unsigned k=0;k<3;k++) {
        setup(6,2,0);
        mock_loaded=k==1;
        assert(!submit_arch(&cmd));
        run_for(45);
        assert(lift.active && lift.mode==(k==1 ? ARM_PRECISION_DROP:ARM_FAST_TRANSIT));
        if(k==2) mock_loaded=1; /* load changed after rise and before rotation */
        for(unsigned i=0;i<1200 && !axis_stream[2].started;i++) run_for(1);
        assert(axis_stream[2].started && axis_stream[2].shaper.taps==(k ? 3:2));
        assert(lift.mode==(k ? ARM_PRECISION_DROP:ARM_FAST_TRANSIT));
    }
    mock_loaded=mock_path_running=mock_tray_ok=mock_claimed=0;
    for(unsigned k=0;k<4;k++) {
        setup(42,2,0);
        arm_cmd_t a={.cmd=ARM_SINGLE,.axis=0,.flags=ARM_SHORT_DROP};
        a.target[0]=(int[]){6000,1699,1700,2400}[k];
        if(k==3) a.rate[0][0]=1050;
        assert(!arm_dispatch(&a));
        run_for(45);
        assert(axis_stream[0].started && !!axis_stream[0].curve.down_jerk==(k>=2));
        float cap=k<2 ? ARM_Z_SPEED_MM_S : k==2 ? 220.f : 105.f;
        assert(axis_stream[0].v_max<=cap && axis_stream[0].v_max>cap-1);
    }
    puts("PASS ZV 2/3 taps including load change, short-drop direction, 25 mm boundary and explicit speed");
}
static void short_test(void)
{
    setup(42,2,0);
    arm_cmd_t a={.cmd=ARM_SINGLE,.axis=0,.flags=ARM_SHORT_DROP,.target={2400}};
    assert(arm_dispatch(&a)==ACK_OK);
    unsigned rest=0,ref=0,first=0,ms=501;
    for(unsigned t=0;t<=500;t++) {
        run_for(1);
        if(plant[0].f6 && !first) {
            first=t;
            ref=(unsigned)lroundf(1000000.f*axis_stream[0].curve.total);
        }
        if(plant[0].fd && fabs(plant[0].v)<.01 && fabs(plant[0].p-24.)<.04 && !rest) rest=t+1;
        if(t%20==0) printf("Z-short %u %.3f %.3f fd=%u\n",t,plant[0].p,plant[0].v,plant[0].fd);
        if(arch_ready(0)) {
            ms=t;
            printf("Z-short ref_us=%u first_start_ms=%u rest_ms=%u ready_ms=%u\n",ref,first,rest,t);
            break;
        }
    }
    assert(arch_ready(0) && plant[0].fd==1 && rest && rest<=215 && ms<=215 && ref<=215000 && !plant[0].fe);
}
static void short_faults(void)
{
    unsigned worst=0;
    for(unsigned k=0;k<16;k++) {
        setup(42,2,0);
        arm_cmd_t a={.cmd=ARM_SINGLE,.axis=0,.flags=ARM_SHORT_DROP,.target={2400}};
        assert(!arm_dispatch(&a));
        run_for(46);
        assert(plant[0].f6 && axis_stream[0].curve.down_jerk);
        if(k==10 || k==11) {
            while(!plant[0].fd && now-origin<200) run_for(1);
            assert(plant[0].fd && !arch_ready(0));
        }
        uint32_t mark=now;
        injected=log_a.fault=k+1;
        switch(k) {
        case 0: case 11: unattended=1; break;
        case 1: drop_z=1; break;
        case 2: freeze=1; break;
        case 3: case 10: excess=1;break;
        case 4: estop=1;arm_latch_estop();break;
        case 5: case 6:
            assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP,.axis=k==5?0:255}));break;
        case 7: plant[0].p+=5;break;
        case 8: case 9: case 12: case 13: break; /* injected into peripheral */
        case 14: motor_bus_x42s_uart_rx_error();break;
        case 15: transport_fault=1;break;
        }
        run_for(180);
        printf("short_fault=%u FE=%u latency_ms=%u code=%02x\n",k,plant[0].fe,
            plant[0].stop-mark,g[0].profile_fault_detail);
        fflush(stdout);
        assert(plant[0].fe && plant[0].stop>=mark && plant[0].stop-mark<100);
        assert(!plant[0].command && !disable_z);
        if(k==3 || k==8 || k==10) assert(g[0].profile_fault_detail==ARM_PROFILE_CURRENT);
        if(plant[0].stop-mark>worst) worst=plant[0].stop-mark;
    }
    printf("PASS short_faults=16/16 hold_FE=16 disable=0 worst_ms=%u\n",worst);
}

static void sag_and_braking(void)
{
    setup(6,2,0);
    sag=1;
    cmd.flags=ARM_TRANSFER_TRAY|ARM_SHORT_DROP;
    cmd.target[0]=12000; cmd.z_vertical_margin_cmm=1000;
    begin_arch();
    unsigned end=0;
    for(unsigned t=1;t<6500;t++) {
        run_for(1);
        if(!lift.active && arch_ready(0)) { end=t; break; }
    }
    assert(saw_cruise && end && end<6500 && arch_ready(1) && arch_ready(2));
    assert(fabs(plant[0].p-120.)<.08 && !plant[0].fe && fast_reads>=4 && fast_gap<=7);
    printf("V6.1 sag=-0.15mm CRUISE_ms=%u arch_done_ms=%u guard=OK poll4_reads=%u max_gap_ms=%u\n",
           saw_cruise,end,fast_reads,fast_gap);
    for(unsigned j=0;j<3;j++) {
        setup(42,2,0);
        pulse_ma=(unsigned[]){1050U, 300U+ARM_Z_CRASH_DELTA_MA+100U, ARM_Z_CRASH_CURRENT_MA+50U}[j];
        log_a.fault=j;
        arm_cmd_t a={.cmd=ARM_SINGLE,.axis=0,.flags=ARM_SHORT_DROP,.target={2400}};
        assert(!arm_dispatch(&a));
        for(unsigned t=0;t<310 && !plant[0].fe && !arch_ready(0);t++) run_for(1);
        /* The bus can issue hard-peak FE before the next 10 ms ArmTask. */
        if(j==2) {
            assert(plant[0].fe && plant[0].stop-trip_sample<=2U);
            run_for(11);
        }
        robot_state_t state={0};
        arm_snapshot(&state,NULL);
        if(!j) assert(pulse_count==3 && !plant[0].fe && arch_ready(0) && !state.fault[0]);
        else assert(pulse_count==3-j && plant[0].fe && state.fault[0]==0xeb &&
                    plant[0].stop-trip_sample<=12U);
        assert(!axis_stream[0].over_current);
        printf("V6.1 18mm cruise=300mA peak=%umA frames=%u FE=%u code=%02x trigger_to_FE_ms=%u\n",
               pulse_ma,pulse_count,plant[0].fe,state.fault[0],j?plant[0].stop-trip_sample:0);
    }
}
#include "arch62.h"
int main(int argc,char **argv)
{
    setvbuf(stdout,NULL,_IONBF,0);
    if (argc==3) {
        out=fopen(argv[1],"wb");trace=fopen(argv[2],"wb");assert(out && trace);
        fprintf(out,"case,flags,gate_cmm,cruise_cmm,z_cmm,x_cmm,r_cdeg,margin_cmm,x_gate_ms,r_gate_ms,guard_ms,first_down_ms,x_ready_ms,r_ready_ms,release_ms,overlap_ms,min_z_mm,min_gap_mm,joined,max_gap_ms,fd_down,slots_us,wire_us,total_ms,start_z_mm,start_x_mm,start_r_deg,r_safe_z_cmm,r_window_cdeg,x_window_cmm,z_speed_x10,z_accel,x_speed_x10,x_accel,r_speed_x10,r_accel,tray_pos,tray_speed,held_axis,held_until_ms,triple_beats,guard_samples,peak_beat_ms\n");
        fprintf(trace,"case,flags,ms,phase,z_mm,x_mm,r_deg,vz_mm_s,z_goal_mm,x_ready,r_ready,ext,z_fd\n");
    }
    for (int i=0;i<4;i++) {
        setup(6,2,0);
        cmd.flags=1+i*2;
        unsigned elapsed=cycle(i,1);
        static unsigned plain[2];
        assert(log_a.triple>0 && log_a.max_slot<8000U && log_a.guard_samples>0);
        if (i<2) {
            assert(!log_a.guard && log_a.first_down>=log_a.release);
            plain[i]=elapsed;
        } else {
            unsigned overlap=log_a.release-log_a.guard;
            assert(log_a.guard && overlap>=200 && overlap<=350);
            assert(log_a.join && log_a.join_gap<=22 && log_a.fd_down==1);
            assert(log_a.first_down>=log_a.guard && log_a.first_down<log_a.guard+10);
            printf("early benefit_ms=%d\n",(int)plain[i-2]-(int)elapsed);
            assert(plain[i-2]>elapsed && log_a.release==log_a.arrived[2]);
        }
    }
    aborts(); hold_faults(); sweep_arch(); select_profiles(); short_test(); short_faults();
    sag_and_braking();
    pulse_ma=sag=0;
    tray_interlock_cases(); backlash_cases(); travel_mail_cases();
    if(out) { fclose(out); fclose(trace); }
    printf("baud=%u peak_us=%u disable_z=%u faults=16\n",MOTOR_BUS_UART_BAUDRATE,peak_us,disable_z);
    assert(!disable_z);
    assert(peak_us<=(MOTOR_BUS_UART_BAUDRATE==512000U ? 7600U:6700U));
    return 0;
}
