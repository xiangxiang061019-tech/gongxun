/* V3.1 regressions. Use the production parser, session and timer/DMA mocks.
 * Reference motion is generated independently in forward/left axes. */
static void test_rotation_axes(void)
{
    const int yaw_deg[] = {0, 90, 180, -90, 37};
    /* Raw wheel signs for positive forward, then positive left. */
    const int wheel[4][2][2] = {
        {{1,-1}, {-1,-1}}, {{1,1}, {1,-1}}, {{-1,1}, {1,1}}, {{-1,-1}, {-1,1}}
    };
    double peak = 0.0, example = 0.0;
    for (unsigned m = 0; m < 4; ++m)
    for (unsigned j = 0; j < sizeof(yaw_deg)/sizeof(yaw_deg[0]); ++j)
    {
        double yaw = yaw_deg[j]*PI_D/180.0;
        double col[2][2];
        for (unsigned axis = 0; axis < 2; ++axis)
        {
            double dist = axis ? 0.5 : 1.0;
            int n = (int)lround(dist/(sqrt(2.0)*PULSE_M));
            ops_cmd_t set = {.cmd=SET_POSE};
            ops_position_t ref = {0, 0, yaw_deg[j]*1000};
            ops_pose_t p = {0};
            boot(0, m);
            memcpy(set.arg, &ref, sizeof(ref));
            (void)transact(set, OPS_OK);
            for (int i = 1; i <= 100; ++i)
            {
                int dn = n*i/100 - n*(i-1)/100;
                steps(wheel[m][axis][0]*dn, wheel[m][axis][1]*dn);
                sensors(0, 0);
                run_tick(10);
                p = take_pose();
                CHECK(!in_flight && (p.flags & POSE_VALID));
                CHECK(abs(p.position.yaw_mdeg-ref.yaw_mdeg) <= 1);
            }
            double x = 0.01*p.position.x_cmm, y = 0.01*p.position.y_cmm;
            double rx = dist*1000*(axis ? -sin(yaw) : cos(yaw));
            double ry = dist*1000*(axis ? cos(yaw) : sin(yaw));
            double error = hypot(x-rx,y-ry);
            CHECK(error < 0.1);
            peak = fmax(peak, error);
            col[axis][0] = x/(1000*dist);
            col[axis][1] = y/(1000*dist);
            if (m == 2 && !axis && yaw_deg[j] == 90)
            {
                CHECK(p.position.x_cmm == 0 && p.position.y_cmm > 0 && fabs(y-1000) < 0.1);
                example = y;
            }
        }
        double det = col[0][0]*col[1][1] - col[0][1]*col[1][0];
        CHECK(fabs(det-1.0) < 0.0003);
    }
    /* A real +90 degree sensor turn, then an exactly representable metre. */
    boot(0, 2);
    ops9_cal_t c = defaults;
    c.scale[0] = c.scale[1] = (float)(1.0/(3974*sqrt(2.0)*PULSE_M));
    (void)transact(calibration(c, 0), OPS_OK);
    for (int i = 1; i <= 100; ++i)
    {
        sensors(i*0.9, 14746);
        step_tick(1);
    }
    steps(-3974,3974);
    sensors(90, 0);
    step_tick(10);
    CHECK(position().x_cmm == 0 && position().y_cmm == 100000 && position().yaw_mdeg == 90000);
    printf("PASS SO2 axes 40 paths, 4 mounts x 5 headings x 2 axes, det +1, peak %.6f mm, +90 forward default (0, %.2f) mm, calibrated (0, 1000.00) mm\n",
           peak,example);
}

static void test_lever_50_30(void)
{
    /* dP/dyaw = (+.03,+.05) m at O fixed. Inverse wheel distances at
     * 45/135 deg are (.02,.08)*dtheta/sqrt(2). Test both unit-scale Q8
     * samples and a common physical scale that gives exact 1:4 STEP counts. */
    double d = PI_D/256.0;
    double unit = 0.02*d/(sqrt(2.0)*PULSE_M);
    double peak[2] = {0}, closure[2] = {0};
    for (int raw = 0; raw <= 1; ++raw)
    for (int sign = -1; sign <= 1; sign += 2)
    {
        ops9_cal_t c = defaults;
        c.lx = 0.05f;
        c.ly = -0.03f;
        if (raw) c.scale[0] = c.scale[1] = (float)unit;
        boot(0, 2);
        (void)transact(calibration(c, 0), OPS_OK);
        Control_zero_pose(0, 0, 37000);
        int a = 0, b = 0;
        for (int k = 1; k <= 512; ++k)
        {
            if (raw)
            {
                steps(sign,4*sign);
                hwt(0x53, (int16_t)(sign*k*128));
                step_tick(1);
            }
            else
            {
                int na = (int)lround(sign*unit*256*k), nb = (int)lround(sign*unit*1024*k);
                append_interval(na-a, nb-b, 0);
                integrate_wheels((float)remainder(sign*k*d,2.0*PI_D));
                a = na;
                b = nb;
            }
            ops_position_t p = position();
            double e = 0.01*hypot(p.x_cmm,p.y_cmm);
            CHECK(e < 0.05 && (Control_flags() & POSE_VALID));
            peak[raw] = fmax(peak[raw], e);
            if (k == 256) CHECK(hypot(confirmed.x,confirmed.y) > 0.116);
            if (k == 512)
            {
                CHECK(abs(p.yaw_mdeg-37000-sign*360000) <= 1);
                closure[raw] = fmax(closure[raw], e);
            }
        }
    }
    printf("PASS lever (50,-30) mm +/-360 deg, Q8 unit scale and STEP scale %.8f, peak %.4f/%.4f mm, closure %.4f/%.4f mm\n",
           unit,peak[0],peak[1],closure[0],closure[1]);
}

static void test_rotated_arcs(void)
{
    /* Clockwise and CCW 112.5 degree arcs. Integrate constant body twist
     * in closed form. Check every gyro preview and the 100 ms replay. */
    const int body[4][2]={{-2,-4},{4,-2},{2,4},{-4,2}};
    const double arm[4][2]={{-.05,.03},{.03,.05},{.05,-.03},{-.03,-.05}};
    double peak = 0;
    unsigned samples = 0;
    for (unsigned m = 0; m < 4; ++m)
    for (int sign = -1; sign <= 1; sign += 2)
    for (int j = 0; j < 36; ++j)
    {
        int yaw = j*10000-179123;
        double psi = yaw*PI_D/180000.0, step = sign*PI_D/160.0;
        double vx = body[m][0]*PULSE_M/sqrt(2.0)/step;
        double vy = body[m][1]*PULSE_M/sqrt(2.0)/step;
        ops9_cal_t c = defaults;
        c.lx = .05f;
        c.ly = -.03f;
        boot(0,m);
        Control_set_cal(&c,0);
        Control_zero_pose(0,0,yaw);
        for (int k = 1; k <= 100; ++k)
        {
            steps(1,3);
            hwt(0x52,(int16_t)(sign*18432));
            if (k == 100) hwt(0x53,(int16_t)(sign*20480));
            step_tick(1);
            double end = psi+k*step;
            double ds = sin(end)-sin(psi), dc = cos(end)-cos(psi);
            double rx = vx*ds+vy*dc-dc*arm[m][0]+ds*arm[m][1];
            double ry = -vx*dc+vy*ds-ds*arm[m][0]-dc*arm[m][1];
            ops_position_t p = position();
            double error = hypot(p.x_cmm*0.01-rx*1000,p.y_cmm*0.01-ry*1000);
            CHECK(error < 0.02 && (Control_flags() & POSE_VALID));
            CHECK(abs(p.yaw_mdeg-yaw-k*sign*1125) <= 1);
            CHECK(pending == (k == 100 ? 0 : k));
            peak = fmax(peak,error);
            ++samples;
        }
    }
    printf("PASS signed SO2 arcs 288 sweeps, %u points, 4 mounts, closed-form peak %.6f mm\n",samples,peak);
}

static int16_t uncalibrated_rate(unsigned sample)
{
    double dps = 0.60 + (sample & 1U ? 0.05 : -0.05);
    return (int16_t)lround(dps*32768.0/2000.0);
}

static void bias_ready(uint32_t start_ms)
{
    init_board(start_ms,2,1);
    for (unsigned k = 0; k < 50; ++k)
    {
        sensors(0,uncalibrated_rate(k));
        step_tick(10);
        CHECK(!imu_para.zupt && !imu_para.still_pp && !imu_para.zupt_updates);
    }
    step_tick(8);
    (void)transact((ops_cmd_t){.cmd=IMU_BIAS_CAL},MOVING);
    CHECK(!imu_para.still_pp && !imu_para.busy);
    sensors(0,uncalibrated_rate(50));
    step_tick(1);
    CHECK(clock_ms-start_ms == 510 && imu_para.still_pp && !imu_para.zupt);
    CHECK((flags() & (POSE_VALID|ZUPT_LOCKED|IMUCAL_BUSY)) == POSE_VALID);
}

static void test_bias_gate(void)
{
    bias_ready(UINT32_MAX-250U);
    ops9_cal_t c = defaults;
    c.scale[0] = 1.025f;
    ops_ack_t save = transact(calibration(c, 1), OPS_OK);
    CHECK(!(save.flags & ZUPT_LOCKED) && (save.flags & CAL_LOADED_FLASH));
    CHECK(flash_clears == 1 && flash_status == 0 && erases == 1);
    current_cal(&c, 1);
    ops_ack_t ack = transact((ops_cmd_t){.cmd=IMU_BIAS_CAL},OPS_OK);
    CHECK((ack.flags & IMUCAL_BUSY) && !(ack.flags & (POSE_VALID|ZUPT_LOCKED)));
    CHECK(!imu_para.still_pp && !state[SENSOR].sending);
    uint32_t start = clock_ms, sent[5] = {0};
    unsigned count = 0;
    while (imu_para.busy && clock_ms-start < 21000)
    {
        step_tick(1);
        if (!state[SENSOR].sending) continue;
        CHECK(count < 5 && phase == count && channels[4].CNDTR == 5);
        CHECK(channels[4].CMAR == (uint32_t)(uintptr_t)writes[count]);
        sent[count++] = clock_ms;
        finish(SENSOR,1);
    }
    CHECK(!imu_para.busy && count == 5 && !cal_retries && !imu_para.still_pp);
    CHECK(sent[2]-sent[1] >= 20000U && clock_ms-start < 20100U);
    CHECK(channels[5].CNDTR == 64 && !imu_frame_length && !imu_para.frame_valid);
    printf("PASS DC +0.60 +/-0.05 dps (codes %d,%d), 499 ms MOVING, 500 ms still_pp=1 zupt=0, SAVE and cmd4 OK, 5 TX, busy cleared in %u ms\n",
           uncalibrated_rate(0),uncalibrated_rate(1),(unsigned)(clock_ms-start));
    sensors(0,0);
    step_tick(1);
    CHECK((flags() & POSE_VALID) && !imu_para.still_pp);
    stationary(800,0,0);
    CHECK(imu_para.still_pp && imu_para.zupt && imu_para.zupt_updates);
}

static void test_pp_resets(void)
{
    const ops_cmd_t request = {.cmd=IMU_BIAS_CAL};
    bias_ready(0);
    ++TIM1->CNT;  /* STEP after the last sample, immediately before execute */
    CHECK(quiet && imu_para.still_pp && execute(clock_ms,&request) == MOVING);
    step_tick(1);
    CHECK(!imu_para.still_pp && !quiet);
    stationary(500,0,10);
    CHECK(!imu_para.still_pp);
    sensors(0,10);
    step_tick(10);
    CHECK(imu_para.still_pp && !imu_para.zupt);
    hwt(0x52,13); /* 3 codes = 0.183 dps, within range */
    step_tick(1);
    CHECK(imu_para.still_pp);
    hwt(0x52,14); /* 4 codes = 0.244 dps */
    hwt(0x52,14); /* same DMA batch must not restore the old window */
    step_tick(1);
    CHECK(!imu_para.still_pp);
    (void)transact(request,MOVING);
    stationary(500,0,14);
    CHECK(imu_para.still_pp);
    USART1->SR = USART_SR_FE;
    USART1_IRQHandler();
    USART1->SR = 0;
    step_tick(1);
    CHECK(!imu_para.still_pp && !imu_para.gyro_valid);
    (void)transact(request,MOVING);
    stationary(520,0,14);
    CHECK(imu_para.still_pp);
    for (int i = 0; i < 2; ++i) { hwt(0x53,0); step_tick(100); }
    CHECK(imu_para.still_pp);
    step_tick(1);
    CHECK(!imu_para.still_pp);
    for (int i = 0; i < 3; ++i) { hwt(0x53,0); step_tick(100); }
    CHECK(!imu_para.gyro_valid && !imu_para.still_pp);
    (void)transact(request,NOT_READY);
    puts("PASS PP gate wheel/late STEP, 3 vs 4 gyro codes, same-batch spike, RX fault, stale gyro and tick rollover");
}

static void test_tx_abort(void)
{
    uint32_t worst = 0, all_error_ms = 0, watchdog_ms = 0;
    for (int mode = 0; mode <= 6; ++mode)
    {
        /* Modes 0..4 permanently fail the selected phase. 5 loses all TX
         * interrupts. 6 succeeds on the last permitted START retry. */
        bias_ready(UINT32_MAX-575U);
        (void)transact((ops_cmd_t){.cmd=IMU_BIAS_CAL},OPS_OK);
        unsigned failed = 0, attempts = 0;
        uint32_t start = clock_ms;
        while (imu_para.busy && clock_ms-start < 21000U)
        {
            if ((clock_ms-start)%19 == 0) hwt(0x52,10);
            step_tick(1);
            if (!state[SENSOR].sending || state[SENSOR].tx_tick != clock_ms) continue;
            ++attempts;
            if (mode == 5) continue;
            int fail = (mode < 5 && phase == mode) || (mode == 6 && phase == START && failed < 5);
            if (fail) ++failed;
            finish(SENSOR,!fail);
        }
        uint32_t elapsed = clock_ms-start;
        CHECK(!imu_para.busy && !(flags() & IMUCAL_BUSY) && !state[SENSOR].sending);
        CHECK(tx_status == READY && !imu_para.frame_valid && !imu_para.rate_available);
        CHECK(!imu_para.still_pp && !imu_frame_length && !state[SENSOR].cursor);
        CHECK(channels[5].CNDTR == 64 && (channels[5].CCR & DMA_CCR_EN));
        CHECK(elapsed < 20500U && attempts <= 15 && cal_retries == 5U);
        CHECK(state[SENSOR].tx_errors == (mode == 6 ? 5U : 6U));
        if (mode < 5) CHECK(failed == 6 && phase == mode);
        if (mode == 0 || mode == 5) CHECK(attempts == 6 && elapsed <= 131U);
        if (mode == 0) all_error_ms = elapsed;
        if (mode == 5) watchdog_ms = elapsed;
        if (mode == 6) CHECK(phase == FINISH && attempts == 15);
        if (elapsed > worst) worst = elapsed;
        (void)transact((ops_cmd_t){.cmd=IMU_BIAS_CAL},NOT_READY);
        sensors(0,0);
        step_tick(1);
        CHECK((flags() & POSE_VALID) && imu_para.gyro_valid && !imu_para.still_pp);
        stationary(510,0,0);
        (void)transact((ops_cmd_t){.cmd=IMU_BIAS_CAL},OPS_OK);
        CHECK(!cal_retries && phase == UNLOCK_START);
    }
    printf("PASS TX abort 5 phases, 5 retries total, persistent error %u ms, lost IRQ %u ms, worst %u ms incl. HW wait, RX and next command recovered\n",
           (unsigned)all_error_ms, (unsigned)watchdog_ms, (unsigned)worst);
}

static void test_covariance_gap(void)
{
    const uint32_t outages[] = {350U,351U,2000U,65000U,UINT32_MAX-10000U};
    for (unsigned n = 0; n < sizeof(outages)/sizeof(outages[0]); ++n)
    {
        uint32_t gap = outages[n];
        init_board(UINT32_MAX-6000U,2,1);
        sensors(0,-2);
        step_tick(1);
        stationary(5000,0.12,-2);
        CHECK(imu_para.zupt && imu_para.zupt_updates && imu_para.still_pp);
        drift_filter_t before = filter;
        CHECK(before.p11 < OPS9_P0_BIAS && before.p52 < OPS9_R_GZ);
        if (gap == 2000U)
        {
            for (unsigned i = 1; i < gap; ++i) step_tick(1);
            CHECK(!imu_para.rate_available && !imu_para.zupt && !imu_para.still_pp);
            CHECK(!imu_para.frame_valid && !(Control_flags() & POSE_VALID));
        }
        sensors(0.60,-2);
        step_tick(gap == 2000U ? 1U : gap);
        CHECK(imu_para.fresh && !imu_para.zupt && !filter.candidate && !filter.rate_ready);
        CHECK(isfinite(imu_para.yaw) && isfinite(imu_para.b_53) && isfinite(imu_para.gyro_z_bias_dps));
        CHECK(filter.b53 == before.b53 && filter.b52 == before.b52);
        if (gap == 350U)
        {
            CHECK(filter.p11 == before.p11 + OPS9_Q_BIAS_MS*gap);
            CHECK(filter.p52 == before.p52 + OPS9_Q_GYRO_MS*gap);
            CHECK(Control_flags() & POSE_VALID);
            continue;
        }
        CHECK(!(Control_flags() & POSE_VALID));
        CHECK(filter.p00 == (before.p00 < OPS9_P0_THETA ? OPS9_P0_THETA : before.p00));
        CHECK(filter.p01 == 0U && filter.p11 == OPS9_P0_BIAS && filter.p52 == OPS9_R_GZ);
        CHECK(filter.theta == before.correction);
        if (gap == 2000U)
            printf("PASS 2000 ms gap p11 %llu -> %llu, p52 %u -> %u, p00 %llu, p01=0, finite, pose invalid until ZERO\n",
                   (unsigned long long)before.p11, (unsigned long long)filter.p11,
                   (unsigned)before.p52, (unsigned)filter.p52, (unsigned long long)filter.p00);
        (void)transact((ops_cmd_t){.cmd=ZERO_ORIGIN},OPS_OK);
        uint32_t count = imu_para.zupt_updates;
        for (int i = 1; i <= 150; ++i)
        {
            sensors(0.60+i*0.0012,-2);
            step_tick(10);
            CHECK(filter.p00 && filter.p11 && filter.p52 && filter.p00 < (1ULL << 32));
            CHECK((double)filter.p00*(double)filter.p11 > (double)filter.p01*(double)filter.p01);
            CHECK(isfinite(imu_para.yaw) && (Control_flags() & POSE_VALID));
            CHECK(!!imu_para.zupt == (i >= 51));
            CHECK((imu_para.zupt_updates != count) == (i >= 71));
        }
        CHECK(filter.p11 < OPS9_P0_BIAS && filter.p52 < OPS9_R_GZ);
    }
    /* Never tighten already larger angle and bias variances during rejoin. */
    boot(0,2);
    filter.p00 = OPS9_P0_THETA+99U;
    filter.p11 = OPS9_P0_BIAS+88U;
    filter.p01 = 777U;
    sensors(0,0);
    step_tick(351);
    CHECK(filter.p00 == OPS9_P0_THETA+99U && filter.p11 == OPS9_P0_BIAS+88U && !filter.p01);
    puts("PASS gap boundary 350/351, 2000, 65000 and near-u32 wrap, covariance SPD and 500+200 ms re-lock");
}

static void test_sticky_flags(void)
{
    init_board(1,2,1);
    ops9_cal_t c = defaults;
    fail_unlock = 1;
    CHECK(!Cal_store(&c) && flash_status == 0x34 && !flash_clears && !erases);
    fail_unlock = 0;
    CHECK(Cal_store(&c) && !flash_status && flash_clears == 1);
    flash_status = 0x34;
    c.lx = 0.1f;
    fail_at = writes_done+1;
    CHECK(!Cal_store(&c) && !flash_status && flash_clears == 2);
    current_cal(&defaults,1);
    fail_at = -1;
    flash_status = 0x34;
    CHECK(Cal_store(&c) && !flash_status && flash_clears == 3);
    current_cal(&c,1);
    CHECK(Cal_store(&c) && flash_clears == 3 && erases == 3);
    puts("PASS Flash W1C 0x34 only after unlock, before erase, failed write rollback and clean retry");
}
