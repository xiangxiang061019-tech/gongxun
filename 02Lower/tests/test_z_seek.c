/* Host-only: real arm task, motor bus owner, DMA ring/parser and encoded frames.
 * Fake only the drive and time. Never opens a port. */
#define main original_dma_test_main
#include "test_bus_dma.c"
#undef main
#include "rk/rk_protocol.h"
test_gpio_t test_gpio_a;
typedef test_gpio_t GPIO_TypeDef;
#define GPIOC GPIOA
#define GPIO_PIN_4 16
#define GPIO_PIN_5 32
#define GPIO_PIN_11 2048
#define GPIO_PIN_12 4096
#define GPIO_PIN_SET 1
typedef int GPIO_PinState;
typedef int IRQn_Type;
enum { GPIO_PIN_RESET, GPIO_MODE_IT_RISING_FALLING, EXTI15_10_IRQn, EXTI9_5_IRQn, EXTI0_IRQn };
#define HAL_NVIC_SetPriority(...) ((void)0)
#define HAL_NVIC_EnableIRQ(irq) ((void)(irq))
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
#define HAL_GPIO_ReadPin(port,pin) ((void)(port),(void)(pin),0)
typedef struct { int Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
#define GPIO_MODE_INPUT 0
#define GPIO_NOPULL 0
#define GPIO_PULLDOWN 0
#define GPIO_PULLUP 0
#define GPIO_SPEED_FREQ_LOW 0
#define HAL_GPIO_Init(port,init) ((void)(port),(void)(init))
#include "../APP/arm/arm_control.c"

enum mode {
    NOMINAL, AT_TOP, UNKNOWN_CURRENT, BELOW_ZERO, AT_WRAP, WITH_X, CALIBRATE, LIMIT_EDGE,
    LOW_RPM_CREEP, HIGH_RPM, NO_RPM, NO_POSITION, NO_FLAGS, BAD_POSITION,
    ENTRY_DISABLED, ENTRY_TRIPPED, AFTER_CLEAR_TRIP, DISABLE, TRIP, FALL, FALL_NO_RPM,
    NO_TOP, BOUNCE, SLIDE_AT_BRAKE, OVERRUN, NO_ARRIVAL, SHORT_BACK, RELEASE_TRIP,
    ZERO_FAIL, ZERO_STALE, ZERO_TRIP, F6_REJECT, F6_LOST, FE_LOST, FD_REJECT, ZERO_REJECT,
    USER_STOP, EMERGENCY, CANCEL_F6, CANCEL_FD, OP_RACE, ARM_STALL, NEGATIVE_RPM,
    STALE_QUEUE, AFTER_TOP, CURRENT_ERR, ZERO_OFF_BY_30, ZERO_OFF_BY_31, MASKED_RPM,
    TRIPPED_OFF, WIRE_STOP, DROP_CONTACT, SLOW_NOT_STUCK, POSITIVE_EDGE,
    BAD_RELEASE, FD_DROP, EARLY_ARRIVAL, STALE_NEAR_ZERO, F6_NAK_AT_TOP, COLD_Z, HOLD_DRIFT
};
static struct {
    enum mode mode;
    int32_t top, start, back;
    unsigned climb;
    uint32_t f6_ms, fe_ms, fd_ms, xstart, prev;
    unsigned polls, max_gap, zf6, zfe, zfd, zclear, zreset, zcurrent, wheel_reads;
    unsigned x4c, x9a, xfd, xclear, r_commands;
    int manual;
} sim;
static uint16_t u16be(const uint8_t *p) { return (uint16_t)(p[0]*256U+p[1]); }
static int32_t goal(const uint8_t *p)
{
    int32_t m = (int32_t)(((uint32_t)u16be(p+9)<<16) | u16be(p+11));
    return p[2] ? -m : m;
}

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
        if (m == HOLD_DRIFT) return sim.top-70;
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
static void position_reply(uint8_t *p, int32_t pos)
{
    uint32_t n = pos<0 ? (uint32_t)-(int64_t)pos : (uint32_t)pos;
    p[2] = (pos<0);
    p[3] = (uint8_t)(n>>24); p[4] = (uint8_t)(n>>16);
    p[5] = (uint8_t)(n>>8); p[6] = (uint8_t)n; p[7] = 0x6B;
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
        position_reply(r,addr==5U ? encoder() : 0);
        len = 8U;
    } else if (f==0x35) {
        r[2] = (m==NEGATIVE_RPM || sim.zfd) ? 1U : 0U;
        uint16_t v = addr==5U ? rpm_mag() : 0U;
        r[3]=(uint8_t)(v>>8); r[4]=(uint8_t)v; r[5]=0x6B; len=6U;
        if (addr<=4U) ++sim.wheel_reads;
    } else if (f==0x3A) r[2] = addr==5U ? status_flags() : 3U;
    if (addr==5U) {
        assert(f!=0x4C && f!=0x9A && f!=0x5C && f!=0x3F && f!=0x9C && f!=0xF3);
        switch (f) {
        case 0x3A:
            if (sim.zf6 && !sim.zfe) {
                unsigned gap = now-sim.prev;
                if (sim.polls++ && gap>sim.max_gap) sim.max_gap=gap;
                sim.prev=now;
            }
            if (m==NO_FLAGS && sim.zf6) len=0U;
            if (m==DROP_CONTACT && sim.zf6 && now-sim.f6_ms>=sim.climb+90U &&
                now-sim.f6_ms<sim.climb+120U) len=0U;
            break;
        case 0x27:
            ++sim.zcurrent;
            r[2]=0x03; r[3]=0x20; r[4]=0x6B; len=5U;
            if (m==UNKNOWN_CURRENT) len=0U;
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
        case 0xF6:
            assert(!sim.zf6 && sim.zreset==1 && zs.pos_start==sim.start);
            assert(p[2]==0U && u16be(p+3)==120U && u16be(p+5)==300U && p[7]==0U);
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
            if (m==POSITIVE_EDGE) sim.top=zs.pos_top;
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
        if (f==0x3B) r[2] = (now-sim.xstart<270U) ? 4U : 0U;
        if (f==0xFD) { assert(p[13]==0U); ++sim.xfd; }
        if (f==0x0A) ++sim.xclear;
    } else if (addr==7U && f!=0x36 && f!=0x3A) ++sim.r_commands;
    motor_bus_x42s_uart_tx_complete();
    if (len) rx_write(r,(uint16_t)len);
    service_bus();
}

static void step_ms(void) { bus_tick(1U); drive(); }

static void verify_origin(void)
{
    assert(g[0].zero_as_max && g[0].homed);
    int32_t zero_at_top = g[0].pos_tenths;
    assert(g[0].zero_raw == zero_at_top-arm_mm_to_tenths(0,g_max_mm[0]));
    assert(g[0].pos_mm==g_max_mm[0] && g[0].target_mm==g_max_mm[0]);
    for (int i=0; i<150; ++i) {
        arm_execute(13,0,15700+i);
        assert(g[0].zero_raw+arm_mm_to_tenths(0,g_max_mm[0])==zero_at_top);
        assert(fabsf(g[0].pos_mm-g_max_mm[0])<0.01f);
        assert(g[0].target_mm>=0 && g[0].target_mm<=g_max_mm[0]);
    }
    g[0].pos_tenths = zero_at_top-900;
    arm_execute(13,0,13000);
    assert(fabsf(g[0].pos_mm-120.f)<0.01f);
    assert(g[0].zero_raw==zero_at_top-11700);
    sim.manual=1;
    arm_execute(5,0,0);
    assert(!g[0].homed && !g[0].zero_as_max);
    for (unsigned k=0;k<250U && !g[0].homed;++k) {
        step_ms();
        if (k%10U==9U) arm_poll(now);
    }
    assert(sim.zclear==2 && g[0].homed && !g[0].zero_as_max);
    assert(g[0].pos_mm==0.f && g[0].target_mm==0.f);
    int32_t old_raw=g[0].zero_raw;
    arm_execute(13,0,16000);
    assert(old_raw==g[0].zero_raw && g[0].pos_mm==0.f);
}

static void scenario(enum mode m, uint8_t expected, unsigned climb, unsigned skew, int verbose)
{
    memset(&sim,0,sizeof(sim));
    memset(g,0,sizeof(g));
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
    sim.climb=(m==AT_TOP || m==F6_NAK_AT_TOP || m==SLOW_NOT_STUCK || m==POSITIVE_EDGE || m==AT_WRAP || m==HIGH_RPM || m==NEGATIVE_RPM) ? 0U : climb;
    sim.top = m==BELOW_ZERO ? -2345 : (m==AFTER_TOP ? 22 : 16120);
    if (m==STALE_NEAR_ZERO) sim.top=135;
    sim.start = sim.top-(int32_t)sim.climb*18/10;
    if (m==COLD_Z) sim.start+=225;
    for (int i=0;i<3;i++) {
        g_mpr[i]=g_cfg[i].mm_per_rev; g_max_mm[i]=g_cfg[i].max_mm;
        g[i].state=ARM_STATE_READY; g[i].flags=ARM_FLAG_MOTOR_OK;
    }
    if (m==STALE_QUEUE)
        assert(motor_bus_x42s_set_velocity(5,-100,500,0)==HAL_OK);
    if (m==CALIBRATE) arm_execute(12,0,3600);
    arm_execute(13,0,15170);
    if (m==WITH_X) arm_execute(ARM_CMD_HOME,1,0);
    arm_execute(ARM_CMD_HOME,0,0);
    for (unsigned k=0;k<18000U;++k) {
        if (k%10U==0U) {
            if (sim.zf6 && now-sim.f6_ms>=100U && now-sim.f6_ms<110U) {
                if (m==USER_STOP) arm_execute(ARM_CMD_STOP,0,0);
                if (m==EMERGENCY) estop=1;
                if (m==OP_RACE) {
                    arm_execute(ARM_CMD_HOME,0,0);
                    arm_execute(5,0,0);
                    arm_execute(13,0,19100);
                    assert(g_max_mm[0]==151.7f && g[0].last_reject==ARM_REJECT_STATE);
                }
            }
            if (!(m==ARM_STALL && sim.zf6 && now-sim.f6_ms>=100U && now-sim.f6_ms<400U))
                arm_poll(now);
            if (m==WIRE_STOP && zs.detail==Z_RETURN && !sim.zfd)
                arm_command(ARM_CMD_STOP,ARM_AXIS_Z,0,0,0);
            if ((m==CANCEL_F6 && zs.detail==Z_SEEK && !sim.zf6) ||
                (m==CANCEL_FD && zs.detail==Z_RETURN && !sim.zfd))
                arm_execute(ARM_CMD_STOP,0,0);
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
    arm_status_t status;
    assert(arm_get_status(0,&status) && status.z_home_detail==expected &&
           status.z_return_cmm==zs.retreat_cmm);
    assert(arm_get_status(1,&status) && !status.z_home_detail && !status.z_return_cmm);
    if (verbose && (m==NOMINAL || m==AT_TOP || m==WITH_X || m==COLD_Z || m==BELOW_ZERO)) {
        printf("  F6-to-FE=%ums; FE-to-FD=%ums; origin=%ld top=%ld absolute_FD=%ld zero_raw=%ld max_mm=%.2f\n",
            (unsigned)(sim.fe_ms-sim.f6_ms),(unsigned)(sim.fd_ms-sim.fe_ms),
            (long)zs.pos_start,(long)zs.pos_top,(long)sim.back,(long)g[0].zero_raw,g_max_mm[0]);
    }
    if (expected==Z_DONE) {
        assert(g[0].state==ARM_STATE_READY && g[0].homed && g[0].zero_as_max && !g[0].fault);
        assert(g[0].pos_mm==g_max_mm[0] && g[0].target_mm==g_max_mm[0]);
        assert(g[0].zero_raw==g[0].pos_tenths-arm_mm_to_tenths(0,g_max_mm[0]));
        assert(sim.zf6==1 && sim.zfe==1 && sim.zfd==1 && sim.zclear==1);
        assert(sim.fe_ms-sim.f6_ms>=370U && sim.fe_ms-sim.f6_ms>=sim.climb+110U);
        assert(sim.fe_ms-sim.f6_ms<sim.climb+500U);
        if (m==DROP_CONTACT) assert(sim.fe_ms-sim.f6_ms>=sim.climb+230U);
        assert(sim.max_gap>=30U && sim.max_gap<=35U && sim.wheel_reads!=0);
        assert(sim.zcurrent>0 && (m==UNKNOWN_CURRENT || m==CURRENT_ERR || zb.fb.phase_ma==800U));
        if (m!=LIMIT_EDGE) assert(zs.retreat_cmm==150U);
        if (m==WITH_X) {
            assert(sim.x4c==1 && sim.x9a==1 && sim.xfd==1 && sim.xclear==1);
            assert(g[1].state==ARM_STATE_READY && g[1].homed && !g[1].zero_as_max);
        }
        if (m==NOMINAL && verbose) verify_origin();
        if (m==CALIBRATE) {
            int32_t upper = g[0].zero_raw + arm_mm_to_tenths(0, g_max_mm[0]);
            arm_execute(12,0,4000);
            assert(upper == g[0].zero_raw + arm_mm_to_tenths(0, g_max_mm[0]));
        }
    } else {
        assert(g[0].state==ARM_STATE_FAULT && g[0].fault && !g[0].homed && !g[0].zero_as_max);
        assert(!(g[0].flags & (ARM_FLAG_HOMED|ARM_FLAG_MOVING)) && sim.zfe>=1U);
        if (m==ENTRY_DISABLED || m==ENTRY_TRIPPED || m==AFTER_CLEAR_TRIP || m==CANCEL_F6)
            assert(sim.zf6==0);
        if (m==FALL || m==FALL_NO_RPM) assert(sim.fe_ms-sim.f6_ms<=650U);
        if (m==CANCEL_FD || m==WIRE_STOP || m==HOLD_DRIFT || m==FE_LOST || m==BOUNCE || m==SLIDE_AT_BRAKE) assert(!sim.zfd);
        if (m!=STALE_NEAR_ZERO && m!=ZERO_FAIL && m!=ZERO_STALE && m!=ZERO_TRIP &&
            m!=ZERO_OFF_BY_31 && m!=ZERO_REJECT) assert(sim.zclear==0);
        if (m==ARM_STALL) assert(sim.fe_ms-sim.f6_ms<230U);
    }
}
static void test_rotate_gate(void)
{
    arm_multi_cmd_t pair = {0};
    const uint8_t z = ARM_AXIS_Z, r = ARM_AXIS_R;
    memset(g, 0, sizeof(g));
    ready=stopped=1;
    assert(ARM_CMD_SET_ROTATE_MIN_Z == 29U && g_r_safe_z_mm == 75.0f);
    arm_execute(29U, r, 5000);
    arm_status_t echo = {0};
    assert(arm_get_status(r, &echo) && echo.r_rotate_min_z_cmm == 5000U);
    assert(g_r_safe_z_mm == 50.0f && !g[r].homed && !g[z].homed);
    for (unsigned i = 0; i < ARM_AXIS_COUNT; ++i) {
        g_mpr[i] = g_cfg[i].mm_per_rev;
        g_max_mm[i] = g_cfg[i].max_mm;
        g[i].state = ARM_STATE_READY;
        g[i].homed = 1;
    }
    arm_execute(29U, r, -1);
    arm_execute(29U, r, 22001);
    arm_execute(29U, z, 0);
    assert(g_r_safe_z_mm == 50.0f);
    /* R5.12: both commanded and measured Z must reach the floor. */
    g[z].target_mm = 49.0f;
    g[z].pos_mm = 49.0f;
    const uint8_t ops[] = {ARM_CMD_MOVE_ABS, ARM_CMD_JOG, ARM_CMD_SET_VEL};
    for (unsigned i = 0; i < sizeof(ops); ++i) {
        g[r].last_reject = ARM_REJECT_NONE;
        arm_execute(ops[i], r, 1000);
        assert(g[r].state == ARM_STATE_READY && g[r].last_reject == ARM_REJECT_Z_LOW);
    }
    g[z].pos_mm = 50.0f;
    g[z].pos_tenths = arm_mm_to_tenths(z,g[z].pos_mm);
    assert(!arm_z_safe_for_rotate());
    g[z].target_mm = 50.0f;
    g[z].pos_mm = 48.99f;
    assert(!arm_z_safe_for_rotate());
    g[z].pos_mm = 49.0f;
    assert(!arm_z_safe_for_rotate());
    g[z].pos_mm = 49.99f;
    assert(!arm_z_safe_for_rotate());
    for (unsigned i = 0; i < sizeof(ops); ++i) {
        g[r].last_reject = ARM_REJECT_NONE;
        arm_execute(ops[i], r, 1000);
        assert(g[r].state == ARM_STATE_READY && g[r].last_reject == ARM_REJECT_Z_LOW);
    }
    g[z].pos_mm = 50.0f;
    assert(arm_z_safe_for_rotate());
    arm_execute(ARM_CMD_MOVE_ABS, r, 1000);
    assert(g[r].state == ARM_STATE_MOVING && g[r].last_reject == ARM_REJECT_NONE);
    for (unsigned i = 0; i < sizeof(ops); ++i) {
        g[z].last_reject = ARM_REJECT_NONE;
        arm_execute(ops[i], z, i == 0U ? 4900 : -100);
        assert(g[z].state == ARM_STATE_READY && g[z].last_reject == ARM_REJECT_Z_LOW);
    }
    g[r].state = ARM_STATE_READY;
    pair.count = 2;
    pair.item[0].axis = r;
    pair.item[0].target_0p01mm = 1500;
    pair.item[1].axis = z;
    pair.item[1].target_0p01mm = 4999;
    arm_run_multi(&pair);
    assert(g[r].last_reject == ARM_REJECT_Z_LOW && g[r].state == ARM_STATE_READY);
    pair.item[1].target_0p01mm = 5000;
    arm_run_multi(&pair);
    assert(g[r].state == ARM_STATE_MOVING && g[z].state == ARM_STATE_MOVING);
    g[r].state = g[z].state = ARM_STATE_READY;
    arm_execute(29U, r, 22000);
    assert(g_r_safe_z_mm == 220.0f && !arm_z_safe_for_rotate());
    arm_execute(29U, r, 0);
    g[z].pos_mm = 0.0f;
    g[z].pos_tenths = 0;
    assert(arm_get_status(r, &echo) && echo.r_rotate_min_z_cmm == 0U);
    assert(g_r_safe_z_mm == 0.0f && arm_z_safe_for_rotate());
    g[z].homed = 0;
    assert(!arm_z_safe_for_rotate());
    arm_execute(29U, r, 7500);
    puts("PASS R gate 29: 49 denied, 50 allowed, 0/220, invalid, unhomed, jog/vel/multi");
}
int main(void)
{
    _Static_assert(RK_ARM_STATUS_PAYLOAD_SIZE==36U, "0x86 size");
    _Static_assert(ARM_CMD_SET_ZERO==5U && ARM_CMD_SET_MAX_MM==13U, "wire op");

    setvbuf(stdout,NULL,_IONBF,0);
    assert(motor_bus_x42s_transport_init()==HAL_OK);
    tx_task_id=osThreadGetId();
    test_rotate_gate();
#define RUN(mode,code) do { printf("%-17s ",#mode); scenario(mode,code,1550U,3U,1); ++cases; } while(0)
    unsigned cases=0;
    RUN(NOMINAL,Z_DONE); RUN(AT_TOP,Z_DONE); RUN(UNKNOWN_CURRENT,Z_DONE);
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
    RUN(CURRENT_ERR,Z_DONE); RUN(ZERO_OFF_BY_30,Z_DONE);
    RUN(ZERO_OFF_BY_31,Z_ZERO_ERROR); RUN(MASKED_RPM,Z_NO_FEEDBACK);
    RUN(TRIPPED_OFF,Z_TRIP_DISABLED); RUN(WIRE_STOP,Z_ABORTED); RUN(DROP_CONTACT,Z_DONE);
    RUN(SLOW_NOT_STUCK,Z_TIMEOUT); RUN(POSITIVE_EDGE,Z_DONE);
    RUN(BAD_RELEASE,Z_RETURN_TIMEOUT); RUN(FD_DROP,Z_ACK_ERROR); RUN(EARLY_ARRIVAL,Z_DONE);
    RUN(STALE_NEAR_ZERO,Z_NO_FEEDBACK); RUN(F6_NAK_AT_TOP,Z_ACK_ERROR);
    RUN(COLD_Z,Z_DONE); RUN(HOLD_DRIFT,Z_UNSTABLE);
    printf("PASS Z feedback homing: %u named cases incl manual zero, op13 and parallel X\n",cases);
    unsigned n=0;
    for (unsigned i=0;i<20;++i) for(unsigned j=0;j<15;++j) {
        scenario((i%2U)?WITH_X:NOMINAL,Z_DONE,300U+317U*j+3U*i,i,0);
        ++n;
    }
    printf("PASS %u timing sweeps with wheel feedback and optional parallel X\n",n);
    return 0;
}
