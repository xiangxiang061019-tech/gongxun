static void test_edges(void)
{
    wheel_sample_t w;
    init_board(1, 2, 1);
    TIM1->CNT = 65530;
    TIM2->CNT = 65534;
    GPIOA->IDR = DIRT1_Pin;
    Encoder_init();
    steps(10, -4);
    steps(-7, 8);
    steps(4, -3);
    Encoder_sample(&w);
    CHECK(!w.quiet && w.count[0] == 7 && w.count[1] == 1);
    steps(23, -18);
    steps(-23, 18);
    Encoder_sample(&w);
    CHECK(!w.quiet && !w.count[0] && !w.count[1]);
    GPIOA->IDR ^= DIRT1_Pin;
    EXTI->PR = DIRT1_Pin;
    EXTI15_10_IRQHandler();
    EXTI->PR = 0;
    Encoder_reset_accum();
    Encoder_sample(&w);
    CHECK(!w.quiet && !w.count[0] && !w.count[1]);
    Encoder_reset_accum();
    Encoder_sample(&w);
    CHECK(w.quiet);
    ++TIM1->CNT;
    Encoder_reset_accum();
    Encoder_sample(&w);
    CHECK(!w.quiet && !w.count[0]); /* real STEP, before new origin */
    steps(65535, -65535);
    Encoder_sample(&w);
    CHECK(w.count[0] == 65535 && w.count[1] == -65535);
    puts("PASS two timer wraps + two direction changes = (+7,+1), zero-net, DIR, STEP and reset isolation");
}

static void test_axes(void)
{
    const int pulses[][2]={{100,0},{0,100},{-100,0},{0,-100},{100,100},{100,-100}};
    for (unsigned j = 0; j < sizeof(pulses)/sizeof(pulses[0]); ++j)
    {
        int a = pulses[j][0], b = pulses[j][1];
        boot(117.0, 2);
        steps(a, b);
        sensors(117.0, 0);
        step_tick(1);
        ops_position_t p = position();
        CHECK(p.x_cmm == lround(-(a-b)*PULSE_M*100000.0/sqrt(2.0)));
        CHECK(p.y_cmm == lround((a+b)*PULSE_M*100000.0/sqrt(2.0)));
        CHECK(!p.yaw_mdeg);
    }
    for (int sign = -1; sign <= 1; sign += 2)
    {
        boot(0, 2);
        steps(150, -150);
        hwt(0x53, (int16_t)(sign * 16384));
        step_tick(1);
        ops_position_t p = position();
        double arc = 150.0 * sqrt(2.0) * PULSE_M * 100000.0 * 2.0/PI_D;
        CHECK(p.x_cmm == lround(-arc) && p.y_cmm == lround(-sign * arc));
        CHECK(p.yaw_mdeg == sign * 90000);
        for (int i = 2; i <= 401; ++i)
        {
            hwt(0x53, (int16_t)(sign * 16384 * i));
            step_tick(1);
            CHECK(position().yaw_mdeg == sign * 90000 * i);
        }
    }
    boot(0, 2);
    ops9_cal_t c = {{0.96f, 1.03f}, {-0.31f, 1.92f}, 0, 0};
    Control_set_cal(&c, 0);
    steps(37, -49);
    hwt(0x53, 0);
    step_tick(7);
    double det = sin(1.92 + 0.31);
    double dx = (37.0*0.96*sin(1.92) + 49.0*1.03*sin(-0.31)) * PULSE_M / det;
    double dy = (-37.0*0.96*cos(1.92) - 49.0*1.03*cos(-0.31)) * PULSE_M / det;
    CHECK(position().x_cmm == lround(-dx*100000.0) && position().y_cmm == lround(dy*100000.0));
    puts("PASS R11 direction=2, signed independent wheels + diagonal axes, +/-90 degree sinc arcs, 100 turns and oblique wheels");
}

static void test_lever(void)
{
    /* Independent inverse construction. Rigid rotation about O gives
     * ds_i = (ly*cos(alpha_i)+lx*sin(alpha_i))*dtheta for direction 2.
     * Quarter-turn mounting reverses both raw counts (X flips after mounting). Choose an
     * exactly realizable l, with BOTH axes nonzero. Each millisecond uses
     * 4 and 8 integer STEP pulses. No idealized fractional pulse input. */
    const double dtheta = PI_D/256.0;
    const double lx = 12.0*PULSE_M/(sqrt(2.0)*dtheta);
    const double ly = -4.0*PULSE_M/(sqrt(2.0)*dtheta);
    const int angles[6] = {90,-90,180,-180,360,-360};
    for (unsigned k = 0; k < 6; ++k)
    {
        int sgn = angles[k] > 0 ? 1 : -1;
        double peak_x = 0, peak_y = 0, peak_p = 0, ox = 0, oy = 0;
        int wire_x = 0, wire_y = 0;
        for (unsigned m = 0; m < 4; ++m)
        {
            boot(0, m);
            ops9_cal_t c = defaults;
            c.lx = (float)lx;
            c.ly = (float)ly;
            Control_set_cal(&c, 0);
            Control_zero_pose(0, 0, 0);
            CHECK(ops9_direction == m);
            for (int i = 1; i <= abs(angles[k])*128/90; ++i)
            {
                int spin = (m & 1U) ? -sgn : sgn;
                steps(4*spin, 8*spin);
                hwt(0x53, (int16_t)(i * 128 * sgn));
                step_tick(1);
                ops_position_t p = position();
                double a = sgn*i*dtheta + (m == 0 ? PI_D : m == 1 ? PI_D/2 : m == 2 ? 0 : -PI_D/2);
                double first = a - sgn*i*dtheta;
                double x = (cos(a)-cos(first))*lx - (sin(a)-sin(first))*ly;
                double y = (sin(a)-sin(first))*lx + (cos(a)-cos(first))*ly;
                double err_x = fabs((double)confirmed.x - x)*1000.0;
                double err_y = fabs((double)confirmed.y - y)*1000.0;
                peak_x = fmax(peak_x, err_x);
                peak_y = fmax(peak_y, err_y);
                peak_p = fmax(peak_p, hypot(confirmed.x, confirmed.y)*1000.0);
                CHECK(err_x < 0.05 && err_y < 0.05);
                xy_t l = lever_delta(epoch_yaw, yaw_left + yaw_origin);
                ox = fmax(ox, fabs((double)confirmed.x + (double)l.x)*1000.0);
                oy = fmax(oy, fabs((double)confirmed.y + (double)l.y)*1000.0);
                if (abs(p.x_cmm) > wire_x) wire_x = abs(p.x_cmm);
                if (abs(p.y_cmm) > wire_y) wire_y = abs(p.y_cmm);
                CHECK(ox < 0.05 && oy < 0.05);
                CHECK(abs(p.x_cmm) < 5 && abs(p.y_cmm) < 5);
                CHECK(abs(p.yaw_mdeg - (int)lround(180000.0*i*sgn/256.0)) <= 1);
                CHECK(Control_flags() & POSE_VALID);
            }
        }
        CHECK(peak_p > 100.0); /* a stationary intersection cannot pass */
        printf("PASS lever %+d deg, all 4 directions, P excursion %.3f mm, max |P-ref| %.6f/%.6f mm, peak O %.6f/%.6f mm, wire %d/%d cmm\n",
               angles[k], peak_p, peak_x, peak_y, ox, oy, wire_x, wire_y);
    }
}

static void ref_step(double *x, double *y, double *a, double d, int u, int v)
{
    double sinc = d == 0.0 ? 1.0 : sin(0.5*d)/(0.5*d);
    double dx = (v-u)*PULSE_M/sqrt(2.0), dy = (u+v)*PULSE_M/sqrt(2.0);
    *x += (dx*cos(*a+d/2) - dy*sin(*a+d/2))*sinc;
    *y += (dx*sin(*a+d/2) + dy*cos(*a+d/2))*sinc;
    *a += d;
}

static void test_bridge(void)
{
    double worst = 0, worst_a = 0;
    for (int j = 0; j < 16; ++j)
    {
        double x = 0, y = 0, a = 0;
        double rate[350];
        int u[350], v[350];
        boot(0, 2);
        for (int i = 0; i < 350; ++i)
        {
            int gyro = (j == 0 ? (i < 175 ? 1475 : -1475) :
                       j == 1 ? 30000 : j == 2 ? -30000 : (int)lround(9100.0*sin(0.023*i+j)));
            u[i] = i%5-1;
            v[i] = i%7-4;
            rate[i] = gyro * 2000.0 / 32768.0 * PI_D/180000.0;
            steps(u[i], v[i]);
            hwt(0x52, (int16_t)gyro);
            ref_step(&x, &y, &a, rate[i], u[i], v[i]);
            if (i == 349 && (j & 1)) hwt(0x53, yaw_code(a * 180.0 / PI_D));
            step_tick(1);
            CHECK(Control_flags() & POSE_VALID);
            if (i >= 120 && !imu_para.fresh) CHECK(Control_flags() & DEGRADED);
            if (i == 349 && (j & 1))
            {
                double target = nearbyint(a * 32768.0/PI_D)*PI_D/32768.0;
                double fix = (target - a)/350.0;
                x = y = a = 0;
                for (int q = 0; q < 350; ++q) ref_step(&x, &y, &a, rate[q]+fix, u[q], v[q]);
                CHECK(!pending && !degraded);
            }
            uint16_t n = pending;
            gyro_run_t before = preview;
            ops_position_t p = position(), p2 = position();
            CHECK(!memcmp(&p, &p2, sizeof(p)) && pending == n && !memcmp(&before, &preview, sizeof(preview)));
            worst = fmax(worst, hypot(0.01*p.x_cmm-1000*x, 0.01*p.y_cmm-1000*y));
            worst_a = fmax(worst_a, fabs(p.yaw_mdeg*0.001 - a*180.0/PI_D));
        }
        if (!(j & 1))
        {
            CHECK(pending == 350);
            sensors(0, 0);
            step_tick(1);
            CHECK(!(Control_flags() & POSE_VALID) && (Control_flags() & DEGRADED));
            (void)transact((ops_cmd_t){.cmd=ZERO_ORIGIN}, OPS_OK);
            CHECK((Control_flags() & POSE_VALID) && !pending && Control_epoch() == 2);
        }
    }
    CHECK(worst < 0.02 && worst_a < 0.001);
    init_board(0, 2, 1);
    hwt(0x53, 100);
    step_tick(1);
    for (unsigned i = 0; i < 200; ++i) step_tick(1);
    CHECK(Control_flags() & POSE_VALID);
    step_tick(1);
    CHECK(!(Control_flags() & POSE_VALID));
    boot(0, 2);
    sensors(0, 0);
    step_tick(10);
    for (int i = 1; i <= 19; ++i)
    {
        step_tick(1);
        CHECK(!!degraded == (i > 15));
    }
    sensors(0, 0);
    step_tick(1);
    CHECK(!degraded);
    printf("PASS 16 x 350 ms variable-rate trajectories, 5600 projections, max %.6f mm / %.7f deg, invalid at 351 ms (201 without gyro)\n",
           worst, worst_a);
}

static void test_bridge_edges(void)
{
    /* Both sensors vanish. A still-recent rate is usable for prediction
     * even if a receive fault makes the wire validity bits drop for a poll. */
    const int length[] = {350, 100, 90};
    for (unsigned k = 0; k < 3; ++k)
    for (int sign = -1; sign <= 1; sign += 2)
    {
        int n = length[k], gz = (k == 2 ? 32767 : 32000) * sign;
        double total = n * 0.001 * gz * 2000.0/32768;
        double rad = nearbyint(total*65536/360.0) * PI_D / 32768.0;
        double x = 0, y = 0, a = 0;
        init_board(0, 2, 1);
        sensors(0, (int16_t)gz);
        step_tick(1);
        for (int i = 1; i <= n; ++i)
        {
            int u = i <= n/2 ? 3 : -2, v = i <= n/2 ? -4 : 5;
            ref_step(&x, &y, &a, rad/n, u, v);
            steps(u, v);
            if (i == 221 || i == 300)
            {
                USART1->SR = i == 300 ? USART_SR_FE : USART_SR_NE;
                USART1_IRQHandler();
                USART1->SR = 0;
            }
            if (i == n) hwt(0x53, yaw_code(total));
            step_tick(1);
            if (i == 221 || i == 300)
                CHECK((flags() & (DEGRADED|GYRO_VALID|IMU_VALID)) == DEGRADED);
            CHECK(Control_flags() & POSE_VALID);
            if (i < n) CHECK(fabs(position().yaw_mdeg*0.001-total*i/n) < 0.001);
        }
        ops_position_t p = position();
        CHECK(!pending && !degraded);
        CHECK(fabs(p.yaw_mdeg*0.001 - rad*180.0/PI_D) < 0.001);
        CHECK(hypot(0.01*p.x_cmm-1000*x, 0.01*p.y_cmm-1000*y) < 0.02);
    }
    boot(0, 2);
    for (int i = 1; i < 200; ++i)
    {
        if (i == 1 || i == 101) hwt(0x52, (int16_t)(i == 1 ? 2000 : -2000));
        steps(i <= 100 ? 1 : -1, 2);
        step_tick(1);
    }
    (void)transact((ops_cmd_t){.cmd=ZERO_ORIGIN}, OPS_OK);
    sensors(0, 0);
    step_tick(1);
    CHECK(!pending && !position().yaw_mdeg && !position().x_cmm && !position().y_cmm);
    puts("PASS 100 ms fast wrap, 90 ms half-turn boundary, 350 ms sensor gap with NE/FE, reversal before ZERO");
}

/* Division-based independent Q30 reference. Half ties go towards +infinity.
 * Test the Q32-tail optimization against the original arithmetic, including
 * all four signed accumulators, independent from the physical SE(2) oracle. */
static int32_t ref_round30(int64_t p)
{
    if (p < 0) return -(int32_t)((-p + ONE/2 - 1) / ONE);
    return (int32_t)((p + ONE/2) / ONE);
}

static void test_fixed(void)
{
    uint32_t rng = 719;
    gyro_run_t g = {0};
    int32_t c = ONE, s = 0, d = 0;
    sums_t sum = {0};
    for (int i = -700; i <= 700; ++i)
    {
        int64_t t = (int64_t)i*ONE + ONE/2;
        for (int offset = -1; offset <= 1; ++offset)
        {
            CHECK(rounded30(t+offset) == ref_round30(t+offset));
            CHECK(rounded32((t+offset)*4) == ref_round30(t+offset));
        }
    }
    for (unsigned i = 0; i < 65536; ++i)
    {
        CHECK((i*34953U >> 22) == i/120);
        CHECK((i*43691U >> 20) == i/24);
    }
    for (int i = 0; i < 350000; ++i)
    {
        if (i % 350 == 0)
        {
            reset_run(&g);
            c = ONE;
            s = 0;
            sum = (sums_t){0};
        }
        rng = rng*1664525U + 1013904223U;
        if (i < 26000) d = (int32_t)lround(sqrt(sqrt((double)i/ONE))*ONE);
        else if (i%9) d = (int32_t)(rng % 150323855U) - 75161927;
        if (i < 26000 && i%2) d = -d;
        int32_t q = ref_round30((int64_t)d*d);
        int32_t fourth = ref_round30((int64_t)q*q);
        if (i < 26000) CHECK(fourth == i);
        int32_t dc = ONE - q/2 + fourth/24;
        int32_t ds = d + ref_round30((int64_t)d * (fourth/120-q/6));
        int32_t arc = ONE + q/12 + fourth/120;
        int32_t nc = ref_round30((int64_t)c*dc - (int64_t)s*ds);
        int32_t ns = ref_round30((int64_t)c*ds + (int64_t)s*dc);
        int32_t mc = ref_round30((((int64_t)c+nc) >> 1)*arc);
        int32_t ms = ref_round30((((int64_t)s+ns) >> 1)*arc);
        interval_t w = {((int32_t)(rng & 65535U)-32768)*256,
                        ((int32_t)(rng >> 16)-32768)*256, d};
        sum.ca += (int64_t)w.a * mc;
        sum.sa += (int64_t)w.a * ms;
        sum.cb += (int64_t)w.b * mc;
        sum.sb += (int64_t)w.b * ms;
        gyro_step(&g, &w, d);
        CHECK(g.c == nc && g.s == ns && g.previous == d);
        CHECK(g.cos_tail_q32 == 4*(dc-ONE) && g.sin_q32 == 4*ds && g.arc_tail_q32 == 4*(arc-ONE));
        CHECK(g.sum.ca == sum.ca && g.sum.sa == sum.sa && g.sum.cb == sum.cb && g.sum.sb == sum.sb);
        c = nc;
        s = ns;
    }
    puts("PASS fixed point: 65536 quotient inputs, fourth-order range 0..25999, 350000 signed Q30 vs Q32 steps identical");
}
