/* Host-only: real arm task, motor bus owner, DMA ring/parser and encoded frames.
 * Fake only the drive and time. Never opens a port. */
#include "mock_bus.h"
enum mode {
    NOMINAL, AT_TOP, UNKNOWN_CURRENT, BELOW_ZERO, AT_WRAP, WITH_X, CALIBRATE, LIMIT_EDGE,
    LOW_RPM_CREEP, HIGH_RPM, NO_RPM, NO_POSITION, NO_FLAGS, BAD_POSITION,
    ENTRY_DISABLED, ENTRY_TRIPPED, AFTER_CLEAR_TRIP, DISABLE, TRIP, FALL, FALL_NO_RPM,
    NO_TOP, BOUNCE, SLIDE_AT_BRAKE, OVERRUN, NO_ARRIVAL, SHORT_BACK, RELEASE_TRIP,
    ZERO_FAIL, ZERO_STALE, ZERO_TRIP, F6_REJECT, F6_LOST, FE_LOST, FD_REJECT, ZERO_REJECT,
    USER_STOP, EMERGENCY, CANCEL_F6, CANCEL_FD, OP_RACE, ARM_STALL, NEGATIVE_RPM,
    STALE_QUEUE, AFTER_TOP, CURRENT_ERR, ZERO_OFF_BY_30, ZERO_OFF_BY_31, MASKED_RPM,
    TRIPPED_OFF, WIRE_STOP, DROP_CONTACT, SLOW_NOT_STUCK, POSITIVE_EDGE,
    BAD_RELEASE, FD_DROP, EARLY_ARRIVAL, STALE_NEAR_ZERO, F6_NAK_AT_TOP, COLD_Z, HOLD_DRIFT, EARLY_SPIKE, SINK_OK, SINGLE_DROP, CURRENT_RETRY, BACKOFF_LOSS, HARD_CURRENT, DELTA_CURRENT
};
static struct {
    enum mode mode;
    int32_t top, start, back;
    unsigned climb;
    uint32_t f6_ms, fe_ms, fd_ms, xstart, prev;
    unsigned polls, max_gap, zf6, zfe, zfd, zclear, zreset, zcurrent, wheel_reads, drops;
    unsigned x4c, x9a, xfd, xclear, r_commands;
    int manual;
} sim;
static int32_t encoder(void)
{
    enum mode m = sim.mode;
    if (sim.zclear) {
        if (m == ZERO_FAIL || m == ZERO_OFF_BY_31) return 31;
        if (m == ZERO_OFF_BY_30) return -30;
        return 0;
    }
    if (sim.zfd) {
        unsigned t = now-sim.fd_ms;
        if (m == BAD_RELEASE) return sim.top - 112; /* 23 counts outside 0.25 mm */
        if (m == OVERRUN && t >= 120U) return sim.top - 199;
        if (m == SHORT_BACK) return sim.top - 80;
        if (m == LIMIT_EDGE) return sim.top - 157; /* 22 counts, inside 0.25 mm */
        int32_t delta = sim.top-sim.back;
        return t < 500U ? sim.top - delta*(int32_t)t/500 : sim.back;
    }
    if (sim.zfe) {
        if (m == HOLD_DRIFT) return sim.top-136;
        if (m == SINK_OK) return sim.top-135;
        if (m == BOUNCE) return sim.top - (int32_t)((now-sim.fe_ms)/30U % 2U)*9;
        if (m == SLIDE_AT_BRAKE) return sim.top-240;
        return sim.top;
    }
    if (!sim.zf6) return sim.start;
    unsigned t = now-sim.f6_ms;
    if ((m==FALL || m==FALL_NO_RPM) && t>=600U) return sim.start+710;
    if (m==SLOW_NOT_STUCK) return sim.top - ((t/30U)%2U)*14;
    if (m==POSITIVE_EDGE) return sim.top - ((t/30U)%2U)*13;
    if (m==COLD_Z && t<250U) return sim.start+(int32_t)(t*t*18U/5000U);
    if (m==COLD_Z && t<sim.climb) return sim.start+(int32_t)(t-125U)*18/10;
    if (m==LOW_RPM_CREEP && t >= 250U) return sim.start+450+(int32_t)(t-250U)/6;
    if (m==NO_TOP || t < sim.climb) return sim.start+(int32_t)t*18/10;
    return sim.top;
}

static uint16_t rpm_mag(void)
{
    if (!sim.zf6 || sim.zclear) return 0U;
    if (sim.zfd) return now-sim.fd_ms < 500U ? 45U : 0U;
    if (sim.zfe) return 0U;
    if (sim.mode==HIGH_RPM || sim.mode==NEGATIVE_RPM) return 51U;
    if (sim.mode==LOW_RPM_CREEP || sim.mode==POSITIVE_EDGE) return 50U;
    if (sim.mode==COLD_Z && now-sim.f6_ms<250U) return (uint16_t)((now-sim.f6_ms)*12U/10U);
    return now-sim.f6_ms < sim.climb || sim.mode==NO_TOP ? 300U : 0U;
}
static uint8_t status_flags(void)
{
    enum mode m = sim.mode;
    if (m==TRIPPED_OFF) return 8U;
    if (m==EARLY_ARRIVAL && sim.zfd) return 3U;
    if (m==ENTRY_TRIPPED || (m==AFTER_CLEAR_TRIP && sim.zreset) ||
        (m==TRIP && sim.zf6 && now-sim.f6_ms>=160U) || (m==RELEASE_TRIP && sim.zfd) ||
        (m==ZERO_TRIP && sim.zclear)) return 9U;
    if (m==ENTRY_DISABLED || (m==DISABLE && sim.zf6 && now-sim.f6_ms>=160U)) return 0U;
    if (sim.zfd && now-sim.fd_ms>=500U && m!=NO_ARRIVAL) return 3U;
    if (sim.zf6 && !sim.zfe && now-sim.f6_ms>=sim.climb) return 5U; /* transient bit 2 */
    return 1U;
}
static void drive(void)
{
    if (phase != BUS_TX) return;
    const uint8_t *p = sent_bytes;
    uint8_t addr = p[0], f = p[1];
    uint8_t r[8] = {addr,f,2U,0x6B};
    unsigned len = 4U;
    enum mode m = sim.mode;
    if (f==0x36) {
        position_reply(r,addr==5U ? encoder() : sim.xfd && addr==6 ? 135:0);
        len = 8U;
    } else if (f==0x35) {
        r[2] = (m==NEGATIVE_RPM || sim.zfd) ? 1U : 0U;
        uint16_t v = addr==5U ? rpm_mag() : 0U;
        r[3]=(uint8_t)(v>>8); r[4]=(uint8_t)v; r[5]=0x6B; len=6U;
        if (addr<=4U && zs.active) ++sim.wheel_reads;
    } else if (f==0x3A) r[2] = addr==5U ? status_flags() : 3U;
    if (addr==5U) {
        assert(f!=0x4C && f!=0x9A && f!=0x5C && f!=0x3F && f!=0x9C && f!=0xF3);
        switch (f) {
        case 0x3A:
            if(zs.active) assert(sim.zreset==1);
            if (sim.zf6 && !sim.zfe) {
                unsigned gap = now-sim.prev;
                if (sim.polls++ && gap>sim.max_gap) sim.max_gap=gap;
                sim.prev=now;
            }
            if (m==NO_FLAGS && sim.zf6) len=0U;
            if (m==SINGLE_DROP && sim.zf6 && now-sim.f6_ms>=sim.climb+90U &&
                !sim.drops) { len=0U; ++sim.drops; }
            if (m==BACKOFF_LOSS && sim.zfd) len=0U;
            if (m==DROP_CONTACT && sim.zf6 && now-sim.f6_ms>=sim.climb+90U &&
                now-sim.f6_ms<sim.climb+120U) len=0U;
            break;
        case 0x27:
            ++sim.zcurrent;
            r[2]=0x03; r[3]=0x20; r[4]=0x6B; len=5U;
            if(m==HARD_CURRENT) { r[2]=(uint8_t)(ARM_Z_CRASH_CURRENT_MA>>8); r[3]=(uint8_t)ARM_Z_CRASH_CURRENT_MA; }
            if(m==DELTA_CURRENT && sim.zf6 && now-sim.f6_ms>=300U) { uint16_t dc=800U+ARM_Z_CRASH_DELTA_MA; r[2]=(uint8_t)(dc>>8); r[3]=(uint8_t)dc; }
            if (m==EARLY_SPIKE) { r[2]=5; r[3]=20; }
            if (m==UNKNOWN_CURRENT || (m==CURRENT_RETRY && sim.zcurrent==1U)) len=0U;
            if (m==CURRENT_ERR) { r[1]=0; r[2]=0xEE; r[3]=0x6B; len=4U; }
            break;
        case 0x35:
            if ((m==NO_RPM && sim.zf6 && now-sim.f6_ms>sim.climb+35U) ||
                (m==FALL_NO_RPM && sim.zf6 && now-sim.f6_ms>=600U)) len=0U;
            if (m==MASKED_RPM && sim.zf6 && now-sim.f6_ms>sim.climb+35U)
                r[0] = 6U; /* wrong motor, same function and a plausible reply */
            break;
        case 0x36:
            if ((m==NO_POSITION && sim.zf6) || (m==ZERO_STALE && sim.zclear)) len=0U;
            if (m==STALE_NEAR_ZERO && sim.zclear) len=0U;
            if (m==BAD_POSITION && sim.zf6) r[2]=2U;
            break;
        case 0x0E: assert(!sim.zf6); ++sim.zreset; break;
        case 0xC6:
            assert(!sim.zf6 && sim.zreset==1 && zs.pos_start==sim.start);
            assert(p[2]==0U && u16be(p+3)==120U && u16be(p+5)==300U && p[7]==0U &&
                   u16be(p+8)==ARM_Z_SEEK_MAX_MA && p[10]==0x6BU);
            ++sim.zf6; sim.f6_ms=now;
            if (m==F6_REJECT || m==F6_NAK_AT_TOP) r[2]=0xE2;
            if (m==F6_LOST) len=0U;
            break;
        case 0xFE:
            assert(p[3]==0U);
            if (!sim.zfe) sim.fe_ms=now;
            ++sim.zfe;
            if (m==FE_LOST && sim.zfe==1U) len=0U;
            break;
        case 0xFD:
            assert(sim.zf6==1 && sim.zfe==1 && !sim.zfd && !sim.zclear);
            assert(now-sim.fe_ms>=180U);
            assert(p[13]==1U && !p[14] && p[15]==0x6B);
            assert(u16be(p+7)==(unsigned)lroundf(1800.f/g_mpr[0]));
            assert(u16be(p+3)==120U && u16be(p+5)==120U);
            if (m==POSITIVE_EDGE || m==SINK_OK) sim.top=zs.pos_top;
            sim.back=goal(p);
            assert(sim.back==sim.top-(int32_t)lroundf(5400.f/g_mpr[0]));
            ++sim.zfd; sim.fd_ms=now;
            if (m==FD_DROP) len=0U;
            if (m==FD_REJECT) r[2]=0xEE;
            break;
        case 0x0A:
            assert(sim.manual || (sim.zfd && now-sim.fd_ms>=530U));
            ++sim.zclear;
            if (m==ZERO_REJECT) r[2]=0xE2;
            break;
        default: assert(!"unexpected Z command");
        }
    } else if (addr==6U) {
        if (f==0x4C) ++sim.x4c;
        if (f==0x9A) { assert(p[2]==2U); ++sim.x9a; sim.xstart=now; }
        if (f==0x3B) {
            if(!g[1].col_seen_busy) assert(now-sim.xstart<60U);
            r[2]=(now-sim.xstart<60U) ? 4U:0U;
        }
        if (f==0xFD) { assert(p[13]==0U); ++sim.xfd; }
        if (f==0x0A) ++sim.xclear;
    } else if (addr==7U && f!=0x36 && f!=0x3A) ++sim.r_commands;
    motor_bus_x42s_uart_tx_complete();
    if (len) rx_write(r,(uint16_t)len);
    service_bus();
}

static void step_ms(void) { ++now; test_dwt.CYCCNT+=180000; service_bus(); drive(); }

static void verify_origin(void)
{
    int32_t before=g[0].zero_raw;
    for(int k=0;k<20;k++) {
        arm_cmd_t cfg={.cmd=ARM_CONFIG,.axis=1,.target={13000+100*k}};
        assert(arm_dispatch(&cfg)==BAD_STATE);
        assert(g[0].zero_raw==before && g_max_mm[0]==151.7f);
    }
}
static void scenario(enum mode m, uint8_t expected, unsigned climb, unsigned skew, int verbose)
{
    memset(&sim,0,sizeof(sim));
    arm_init(); motor_bus_chassis_init(); ready=stopped=1; init_pending=0; have_bus_end=0;
    memset(&zs,0,sizeof(zs));
    memset(&zb,0,sizeof(zb));
    memset(axis_cache,0,sizeof(axis_cache));
    memset(addr_timeout_count,0,sizeof(addr_timeout_count));
    memset(addr_offline_until_ms,0,sizeof(addr_offline_until_ms));
    memset(motion_fail_count,0,sizeof(motion_fail_count));
    memset(quiet,0,sizeof(quiet));
    z_flight=z_stop_tries=0;
    pending_position_mask=pending_status_mask=pending_homing_mask=0;
    have_queued=0; phase=BUS_IDLE; estop=0; feedback_enabled=1; transport_fault=0;
    motion_blocked_mask=0; rx_frame_used=0; rx_head=rx_tail; have_tx_end=0;
    osMessageQueueReset(tx_queue);
    now = m==AT_WRAP ? UINT32_MAX-300U : 1234U;
    next_query_ms=now+skew; next_rpm_ms=now; next_control_ms=now;
    sim.mode=m;
    sim.climb=(m==EARLY_SPIKE || m==AT_TOP || m==F6_NAK_AT_TOP || m==SLOW_NOT_STUCK || m==POSITIVE_EDGE || m==AT_WRAP || m==HIGH_RPM || m==NEGATIVE_RPM) ? 0U : climb;
    sim.top = m==BELOW_ZERO ? -2345 : (m==AFTER_TOP ? 22 : 16120);
    if (m==STALE_NEAR_ZERO) sim.top=135;
    sim.start = sim.top-(int32_t)sim.climb*18/10;
    if (m==COLD_Z) sim.start+=225;
    for (int i=0;i<3;i++) {
        g[i].next_pos_ms=now+200;
        g[i].state=ARM_STATE_READY; g[i].flags=ARM_FLAG_MOTOR_OK;
    }
    if (m==STALE_QUEUE)
        assert(motor_bus_x42s_set_velocity(5,-100,500,0)==HAL_OK);
    assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_CONFIG,.axis=1,.target={15170}})==0);
    if (m==WITH_X) assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_HOME,.axis=1}));
    assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_HOME}));
    for (unsigned k=0;k<18000U;++k) {
        if (k%10U==0U) {
            if (sim.zf6 && now-sim.f6_ms>=100U && now-sim.f6_ms<110U) {
                if (m==USER_STOP) assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP}));
                if (m==EMERGENCY) { estop=1; arm_latch_estop(); }
                if (m==OP_RACE) {
                    assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_HOME})==BUSY);
                    assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_SET_ZERO})==BUSY);
                    assert(arm_dispatch(&(arm_cmd_t){.cmd=ARM_CONFIG,.axis=1,.target={19100}})==BUSY);
                    assert(g_max_mm[0]==151.7f);
                }
            }
            if (!(m==ARM_STALL && sim.zf6 && now-sim.f6_ms>=100U && now-sim.f6_ms<400U))
                arm_poll(now);
            if (m==WIRE_STOP && zs.detail==Z_RETURN && !sim.zfd)
                assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP}));
            if ((m==CANCEL_F6 && zs.detail==Z_SEEK && !sim.zf6) ||
                (m==CANCEL_FD && zs.detail==Z_RETURN && !sim.zfd))
                assert(!arm_dispatch(&(arm_cmd_t){.cmd=ARM_STOP}));
            if (g[0].state==ARM_STATE_FAULT ||
                (g[0].homed && (m!=WITH_X || g[1].homed))) break;
        }
        step_ms();
    }
    for (int k=0;k<35;++k) step_ms();
    if (verbose || zs.detail!=expected)
        printf("mode=%02d expected=%02X got=%02X f6=%u fe=%u fd=%u zero=%u retreat_cmm=%u gap=%u\n",
               (int)m,expected,zs.detail,sim.zf6,sim.zfe,sim.zfd,sim.zclear,zs.retreat_cmm,sim.max_gap);
    assert(!zb.active && !zs.active && !z_stop_tries && zs.detail==expected && !sim.r_commands);
    robot_state_t state={0};
    arm_snapshot(&state,NULL);
    assert(state.fault[0]==(expected==Z_DONE?0:expected));
    if (verbose && (m==NOMINAL || m==AT_TOP || m==WITH_X || m==COLD_Z || m==BELOW_ZERO)) {
        printf("  F6-to-FE=%ums; FE-to-FD=%ums; origin=%ld top=%ld absolute_FD=%ld zero_raw=%ld max_mm=%.2f\n",
            (unsigned)(sim.fe_ms-sim.f6_ms),(unsigned)(sim.fd_ms-sim.fe_ms),
            (long)zs.pos_start,(long)zs.pos_top,(long)sim.back,(long)g[0].zero_raw,g_max_mm[0]);
    }
    if (expected==Z_DONE) {
        assert(g[0].state==ARM_STATE_READY && g[0].homed && !g[0].fault);
        assert(g[0].pos_mm==g_max_mm[0] && g[0].target_mm==g_max_mm[0]);
        assert(g[0].zero_raw==g[0].pos_tenths-arm_mm_to_tenths(0,g_max_mm[0]));
        assert(sim.zf6==1 && sim.zfe==1 && sim.zfd==1 && sim.zclear==1);
        if (m==EARLY_SPIKE) assert(sim.fe_ms-sim.f6_ms>=60U && sim.fe_ms-sim.f6_ms<150U);
        else assert(sim.fe_ms-sim.f6_ms>=370U && sim.fe_ms-sim.f6_ms>=sim.climb+110U);
        assert(sim.fe_ms-sim.f6_ms<sim.climb+500U);
        if (m==DROP_CONTACT || m==SINGLE_DROP) assert(sim.fe_ms-sim.f6_ms>=sim.climb+220U);
        if (m==SINGLE_DROP) assert(sim.drops==1U);
        if (m==CURRENT_RETRY) assert(sim.zcurrent>=4U);
        assert(sim.max_gap>=ARM_Z_SEEK_SAMPLE_MS && sim.max_gap<=ARM_Z_SEEK_SAMPLE_MS+5U && sim.wheel_reads==0);
        assert(sim.zcurrent>0 && (m==UNKNOWN_CURRENT || m==CURRENT_ERR || zb.fb.phase_ma==(m==EARLY_SPIKE ? 1300U : 800U)));
        if (m!=LIMIT_EDGE) assert(zs.retreat_cmm==150U);
        if (m==WITH_X) {
            assert(sim.x4c==1 && sim.x9a==1 && sim.xfd==1 && sim.xclear==0);
            assert(g[1].state==ARM_STATE_READY && g[1].homed);
        }
        if (m==NOMINAL && verbose) verify_origin();
        if (m==CALIBRATE) {
            int32_t upper = g[0].zero_raw + arm_mm_to_tenths(0, g_max_mm[0]);
            verify_origin();
            assert(upper == g[0].zero_raw + arm_mm_to_tenths(0, g_max_mm[0]));
        }
    } else {
        assert(g[0].state==ARM_STATE_FAULT && g[0].fault && !g[0].homed);
        assert(!(g[0].flags & (ARM_FLAG_HOMED|ARM_FLAG_MOVING)) && sim.zfe>=1U);
        if (m==ENTRY_DISABLED || m==ENTRY_TRIPPED || m==AFTER_CLEAR_TRIP || m==CANCEL_F6)
            assert(sim.zf6==0);
        if (m==FALL || m==FALL_NO_RPM) assert(sim.fe_ms-sim.f6_ms<=650U);
        if (m==CANCEL_FD || m==WIRE_STOP || m==HOLD_DRIFT || m==FE_LOST || m==BOUNCE || m==SLIDE_AT_BRAKE) assert(!sim.zfd);
        if (m!=STALE_NEAR_ZERO && m!=ZERO_FAIL && m!=ZERO_STALE && m!=ZERO_TRIP &&
            m!=ZERO_OFF_BY_31 && m!=ZERO_REJECT) assert(sim.zclear==0);
        if (m==ARM_STALL) assert(sim.fe_ms-sim.f6_ms<=150U);
        if (m==NO_POSITION || m==BAD_POSITION || m==NO_FLAGS)
            assert(sim.fe_ms-sim.f6_ms<=81U);
        if (m==BACKOFF_LOSS) assert(sim.zfe>=2 && !sim.zclear);
    }
}
int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    assert(motor_bus_x42s_transport_init()==HAL_OK);
    tx_task_id=osThreadGetId();

#define RUN(mode,code) do { printf("%-17s ",#mode); scenario(mode,code,1550U,3U,1); ++cases; } while(0)
    unsigned cases=0;
    RUN(NOMINAL,Z_DONE); RUN(AT_TOP,Z_DONE); RUN(UNKNOWN_CURRENT,Z_NO_FEEDBACK);
    RUN(BELOW_ZERO,Z_DONE); RUN(AT_WRAP,Z_DONE); RUN(WITH_X,Z_DONE);
    RUN(CALIBRATE,Z_DONE); RUN(LIMIT_EDGE,Z_DONE);
    RUN(LOW_RPM_CREEP,Z_TIMEOUT); RUN(HIGH_RPM,Z_TIMEOUT);
    RUN(NO_RPM,Z_NO_FEEDBACK); RUN(NO_POSITION,Z_NO_FEEDBACK);
    RUN(NO_FLAGS,Z_NO_FEEDBACK); RUN(BAD_POSITION,Z_NO_FEEDBACK);
    RUN(ENTRY_DISABLED,Z_DISABLED); RUN(ENTRY_TRIPPED,Z_PROTECTED);
    RUN(AFTER_CLEAR_TRIP,Z_PROTECTED); RUN(DISABLE,Z_DISABLED); RUN(TRIP,Z_PROTECTED);
    RUN(FALL,Z_FALL); RUN(FALL_NO_RPM,Z_FALL); RUN(NO_TOP,Z_TIMEOUT);
    RUN(BOUNCE,Z_UNSTABLE); RUN(SLIDE_AT_BRAKE,Z_OVER_RETURN);
    RUN(OVERRUN,Z_OVER_RETURN); RUN(NO_ARRIVAL,Z_RETURN_TIMEOUT);
    RUN(SHORT_BACK,Z_RETURN_TIMEOUT); RUN(RELEASE_TRIP,Z_PROTECTED);
    RUN(ZERO_FAIL,Z_ZERO_ERROR); RUN(ZERO_STALE,Z_NO_FEEDBACK);
    RUN(ZERO_TRIP,Z_PROTECTED); RUN(F6_REJECT,Z_ACK_ERROR); RUN(F6_LOST,Z_ACK_ERROR);
    RUN(FE_LOST,Z_ACK_ERROR); RUN(FD_REJECT,Z_ACK_ERROR); RUN(ZERO_REJECT,Z_ACK_ERROR);
    RUN(USER_STOP,Z_ABORTED); RUN(EMERGENCY,Z_ABORTED); RUN(CANCEL_F6,Z_ABORTED);
    RUN(CANCEL_FD,Z_ABORTED); RUN(OP_RACE,Z_DONE); RUN(ARM_STALL,Z_ACK_ERROR);
    RUN(NEGATIVE_RPM,Z_TIMEOUT); RUN(STALE_QUEUE,Z_DONE); RUN(AFTER_TOP,Z_DONE);
    RUN(CURRENT_ERR,Z_NO_FEEDBACK); RUN(ZERO_OFF_BY_30,Z_DONE);
    RUN(ZERO_OFF_BY_31,Z_ZERO_ERROR); RUN(MASKED_RPM,Z_NO_FEEDBACK);
    RUN(TRIPPED_OFF,Z_TRIP_DISABLED); RUN(WIRE_STOP,Z_ABORTED); RUN(DROP_CONTACT,Z_DONE);
    RUN(SLOW_NOT_STUCK,Z_TIMEOUT); RUN(POSITIVE_EDGE,Z_DONE);
    RUN(BAD_RELEASE,Z_RETURN_TIMEOUT); RUN(FD_DROP,Z_ACK_ERROR); RUN(EARLY_ARRIVAL,Z_DONE);
    RUN(STALE_NEAR_ZERO,Z_NO_FEEDBACK); RUN(F6_NAK_AT_TOP,Z_ACK_ERROR);
    RUN(COLD_Z,Z_DONE); RUN(HOLD_DRIFT,Z_OVER_RETURN);
    RUN(EARLY_SPIKE,Z_DONE); RUN(SINK_OK,Z_DONE);
    RUN(SINGLE_DROP,Z_DONE); RUN(CURRENT_RETRY,Z_DONE); RUN(BACKOFF_LOSS,Z_NO_FEEDBACK);
    RUN(HARD_CURRENT,0x95); RUN(DELTA_CURRENT,0x95);
    printf("PASS Z feedback homing: %u named cases incl current loss/trips, immutable Z_MAX and parallel X\n",cases);
    unsigned n=0;
    for (unsigned i=0;i<20;++i) for(unsigned j=0;j<15;++j) {
        scenario((i%2U)?WITH_X:NOMINAL,Z_DONE,300U+317U*j+3U*i,i,0);
        ++n;
    }
    printf("PASS %u timing sweeps with wheel polling paused and optional parallel X\n",n);
    return 0;
}
