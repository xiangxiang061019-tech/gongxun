static void assert_covariance(void)
{
    double p00 = (double)filter.p00, p01 = (double)filter.p01, p11 = (double)filter.p11;
    CHECK(p00 > 0 && p11 >= P_FLOOR && filter.p52 > 0U);
    CHECK(p00*p11 > p01*p01);
}

static void test_pose_reset(void)
{
    const int32_t ys[] = {0, 180000, -180000, 7770123, -8299321, INT32_MIN, INT32_MAX, 1, -1};
    boot(0, 3);
    stationary(9000, 0.15, -2);
    CHECK(imu_para.zupt && filter.locked && imu_para.zupt_updates);
    CHECK(fabs((double)imu_para.b_53 * 180.0/PI_D - 0.15) < 0.02);
    CHECK(fabs((double)imu_para.gyro_z_bias_dps + 0.1220703125) < 0.01);
    CHECK(!state[SENSOR].sending && !channels[4].CNDTR);
    double b53 = (double)imu_para.b_53 * 180.0 / PI_D;
    double b52 = (double)imu_para.gyro_z_bias_dps;
    drift_filter_t prior;
    memcpy(&prior, &filter, sizeof(prior));
    /* 65,537 successive operations check both sides of the nonzero wrap. */
    for (unsigned i = 0; i < 65537; ++i)
    {
        uint16_t prev = Control_epoch();
        Control_zero_pose(0, 0, 0);
        CHECK(Control_epoch() == (prev == UINT16_MAX ? 1U : (uint32_t)prev + 1U));
        CHECK(!memcmp(&filter, &prior, sizeof(filter)) && imu_para.zupt);
        CHECK(!pending && !pending_angle && !activity && ops9_direction == 3U);
    }
    for (unsigned i = 0; i < sizeof(ys)/sizeof(ys[0]); ++i)
    {
        ops_position_t set = {i % 2 ? INT32_MIN : 2471, i % 2 ? INT32_MAX : -1253, ys[i]};
        ops_cmd_t cmd = {.cmd=SET_POSE};
        memcpy(cmd.arg, &set, 12);
        ops_ack_t ack = transact(cmd, OPS_OK);
        ops_position_t p = position();
        CHECK((ack.flags & ZUPT_LOCKED) && !memcmp(&p, &set, sizeof(p)));
        CHECK(fabsf(yaw_origin) <= OPS9_PI && !memcmp(&filter, &prior, sizeof(filter)));
        CHECK(ops9_direction == 3);
    }
    for (unsigned t = 1; t <= 1500; ++t)
    {
        if (t % 10 == 1) sensors(0.15*(9.009 + t*0.001), -2);
        if (t % 10 == 4)
        {
            uint16_t prev = Control_epoch();
            memcpy(&prior, &filter, sizeof(filter));
            command((uint16_t)t, (ops_cmd_t){.cmd=ZERO_ORIGIN});
            run_tick(1);
            ops_ack_t ack = take_ack((uint16_t)t, ZERO_ORIGIN, OPS_OK);
            ops_pose_t p = take_pose();
            CHECK(ack.epoch_id == prev + 1 && ack.epoch_id == p.epoch_id);
            CHECK((ack.flags & ZUPT_LOCKED) && (p.flags & ZUPT_LOCKED));
            CHECK(!memcmp(&filter, &prior, sizeof(filter)) && imu_para.zupt);
            CHECK(p.b53_mdps == lround((double)imu_para.b_53 * 180000.0/PI_D));
            CHECK(p.b52_mdps == lround((double)imu_para.gyro_z_bias_dps * 1000));
            CHECK(p.gz_cdps == lround(((double)imu_para.gyro_z_dps - (double)imu_para.gyro_z_bias_dps)*100));
            CHECK(!p.position.x_cmm && !p.position.y_cmm && !p.position.yaw_mdeg);
        }
        else step_tick(1);
        CHECK((flags() & ZUPT_LOCKED) && filter.locked && ops9_direction == 3U);
    }
    printf("PASS standby b53=%.7f b52=%.7f deg/s, 65537 local + 150 wire zeros, all filter bytes unchanged, 1500 ms unbroken ZUPT\n",
           b53, b52);
    clock_t start = clock();
    for (unsigned i = 0; i < 1000000U; ++i) Control_zero_pose(0, 0, 0);
    double host_us = (double)(clock() - start)/CLOCKS_PER_SEC;
    CHECK(host_us < 20.0);
    printf("PASS host ZERO mean %.6f us (1M calls, host timing only, target evidence in M3 trace)\n", host_us);

    boot(179.9, 2);
    steps(1000, -1000);
    hwt(0x52, 2000);
    step_tick(50);
    CHECK(pending == 50 && position().x_cmm != 0);
    (void)transact((ops_cmd_t){.cmd=ZERO_ORIGIN}, OPS_OK);
    CHECK(!pending && !position().x_cmm && !position().yaw_mdeg && !position().y_cmm);
    /* Continue at the previous rate across the absolute yaw wrap. */
    sensors(179.9+2000.0*2000.0/32768.0*0.061, 2000);
    step_tick(10);
    CHECK(abs(position().yaw_mdeg - 1221) <= 6 && !position().x_cmm);
    puts("PASS int32 pose extrema and multi-turn split, moving rebase clears pending only, gyro continuity across wrap");
}

static void test_zero_control(void)
{
    /* Learn normally on both runs. Match every byte with a no-command
     * control, including ticks with a fresh Kalman update and a command. */
    static drift_filter_t reference[2000];
    static IMU_para_t readings[2000];
    for (int pass = 0; pass < 2; ++pass)
    {
        boot(0, 2);
        stationary(2000, 0.15, -2);
        for (unsigned i = 0; i < 2000U; ++i)
        {
            if (i % 10U == 9U)
                sensors(0.15*(2.001 + 0.001*i), (int16_t)(-2 + (i/10)%2));
            if (pass && i % 5U == 4U)
                (void)transact((ops_cmd_t){.cmd=ZERO_ORIGIN}, OPS_OK);
            else step_tick(1);
            CHECK(imu_para.zupt && (flags() & ZUPT_LOCKED));
            if (!pass)
            {
                memcpy(reference+i, &filter, sizeof(filter));
                memcpy(readings+i, &imu_para, sizeof(imu_para));
            }
            else
            {
                CHECK(!memcmp(reference+i, &filter, sizeof(filter)));
                CHECK(!memcmp(readings+i, &imu_para, sizeof(imu_para)));
                CHECK(Control_epoch() == 1U + (i+1U)/5U);
            }
        }
    }
    puts("PASS matched no-command control: 400 zeros incl. 200 on fresh updates, 2000/2000 identical filters and IMU snapshots");
}

static void test_imu_gates(void)
{
    uint8_t f[11];
    init_board(UINT32_MAX-200U, 2, 1);
    make_imu(f, 0x53U, 512);
    f[10] ^= 4;
    push(SENSOR, f, 11);
    step_tick(1);
    CHECK(!imu_para.frame_valid && !Control_epoch() && imu_para.frame_error_count);
    f[10] ^= 4;
    push(SENSOR, f, 6); step_tick(1);
    USART1->SR = USART_SR_FE;
    USART1_IRQHandler(); USART1->SR = 0;
    step_tick(1);
    push(SENSOR, f + 6, 5); step_tick(1);
    CHECK(!Control_epoch());
    push(SENSOR, f, 11); step_tick(1);
    CHECK(imu_para.frame_count == 1 && Control_epoch() == 1);
    for (unsigned i = 0; i < 20; ++i)
    {
        sensors(2.8125, (i & 1U) ? 2 : -2);
        step_tick(100);
        CHECK(!imu_para.zupt && !imu_para.zupt_updates);
    }
    for (unsigned i = 0; i < 20; ++i)
    {
        sensors(0.1*i, 0); step_tick(100);
        CHECK(!imu_para.zupt);
    }
    for (unsigned i = 0; i < 20; ++i)
    {
        sensors(2.0, 5); step_tick(100);
        CHECK(!imu_para.zupt);
    }
    for (unsigned i = 0; i < 20; ++i)
    {
        Encoder_dir_edge(0, (uint16_t)TIM1->CNT, (uint8_t)(i & 1U));
        sensors(2.0, 0); step_tick(100);
        CHECK(!imu_para.zupt);
    }
    for (unsigned i = 0; i < 12; ++i)
    {
        sensors(2.0, 0); step_tick(100);
        CHECK(!!imu_para.zupt == (i >= 5));
        CHECK(!!imu_para.zupt_updates == (i >= 7));
    }
    uint32_t updates = imu_para.zupt_updates;
    filter.anchor += (uint32_t)(OPS9_RAD_PER_DEG / RAD_PER_PHASE);
    sensors(2.0, 0); step_tick(100);
    CHECK(!imu_para.zupt && updates == imu_para.zupt_updates);
    for (int sign = -1; sign <= 1; sign += 2)
    {
        init_board(0, 2, 1);
        for (unsigned i = 0; i < 7; ++i) { sensors(0, (int16_t)(4*sign)); step_tick(100); }
        CHECK(imu_para.zupt);
        sensors(0, (int16_t)(6*sign)); step_tick(10);
        CHECK(imu_para.zupt);
        sensors(0, (int16_t)(7*sign)); step_tick(10);
        CHECK(!imu_para.zupt);
        reset_drift();
        filter.gyro_code = (int16_t)(100*sign);
        for (unsigned i = 0; i < 1000; ++i)
        {
            ++gyro_serial;
            eskf_predict(50);
            eskf_update(sign * 5000000);
            CHECK(abs(filter.b52) <= B52_LIMIT && abs(filter.b53) <= B53_LIMIT);
        }
        CHECK(filter.b52 == sign * B52_LIMIT && filter.b53 == sign * B53_LIMIT);
    }
    boot(0, 2);
    stationary(800, 0, 0);
    CHECK(imu_para.zupt);
    steps(10,-9); steps(-10,9);
    step_tick(1);
    CHECK(!imu_para.zupt);
    puts("PASS IMU resync, tick wrap, ZUPT 500+200 ms, pivot, vibration, reversal, DIR, innovation, hysteresis, bias clamps");
}

static void test_stops(void)
{
    const unsigned periods[] = {100, 20, 10, 5, 100};
    for (unsigned pass = 0; pass < 5; ++pass)
    {
        unsigned period = periods[pass];
        double target = pass == 4 ? -0.15 : 0.15, angle = 178.0, est[3];
        boot(angle, 2);
        for (unsigned stop = 0; stop < 3; ++stop)
        {
            int seen = 0;
            float anchor = 0;
            for (unsigned t = 1; t <= 3000; ++t)
            {
                int motion = t <= 1000U;
                angle += (motion ? 0.09 : 0.0) + target*0.001;
                if (motion) steps(1, -1);
                if (t % period == 0) sensors(angle, motion ? 1473 : -2);
                step_tick(1);
                assert_covariance();
                CHECK((flags() & POSE_VALID) && (t > 1500 || !imu_para.zupt));
                if (imu_para.zupt)
                {
                    if (!seen) anchor = imu_para.yaw;
                    CHECK(imu_para.yaw == anchor);
                    seen = 1;
                }
                if (t > 1750) CHECK(imu_para.zupt);
            }
            CHECK(seen);
            est[stop] = (double)imu_para.b_53 *180.0/PI_D;
        }
        CHECK(fabs(est[2]-target) < 0.02 && fabs((double)imu_para.gyro_z_bias_dps + 0.1220703125) < 0.01);
        printf("PASS %u Hz, 3 stops: b53 %.6f %.6f %.6f, b52 %.6f deg/s\n",
            1000U/period, est[0], est[1], est[2], (double)imu_para.gyro_z_bias_dps);
    }
}

static void test_imu_cal(void)
{
    boot(0, 2);
    stationary(850, 0.0, 0);
    (void)transact((ops_cmd_t){.cmd=SET_POSE,.arg={0x10,1,0,0}}, OPS_OK);
    uint16_t prior_epoch = Control_epoch();
    CHECK(!channels[4].CNDTR);
    ops_ack_t ack = transact((ops_cmd_t){.cmd=IMU_BIAS_CAL}, OPS_OK);
    CHECK((ack.flags & IMUCAL_BUSY) && !(ack.flags & POSE_VALID));
    (void)transact((ops_cmd_t){.cmd=ZERO_ORIGIN}, BUSY);
    (void)transact((ops_cmd_t){.cmd=IMU_BIAS_CAL}, BUSY);
    (void)transact((ops_cmd_t){.cmd=GET_CAL}, OPS_OK);
    const unsigned expected[] = {0, 1, 2, 3, 2, 3, 4};
    unsigned n = 0, last = 0;
    for (unsigned t = 1; t <= 21000; ++t)
    {
        if (state[SENSOR].sending)
        {
            CHECK(n < 7 && channels[4].CNDTR == 5 && channels[4].CCR == 0x9B);
            CHECK(channels[4].CMAR == (uint32_t)(uintptr_t)writes[expected[n]]);
            if (n == 2) CHECK(t-last >= 20000);
            else if (n) CHECK(t-last >= 20);
            last = t;
            finish(SENSOR, n != 3);
            ++n;
        }
        if (!(t % 10)) sensors(0, 0);
        step_tick(1);
        if (imu_para.busy) CHECK(!(Control_flags() & POSE_VALID));
    }
    CHECK(n == 7 && !imu_para.busy && Control_epoch() == prior_epoch);
    CHECK(position().x_cmm == 272 && (Control_flags() & POSE_VALID));
    CHECK(writes[1][2] == 0x48 && writes[1][3] == 1 && writes[3][2] == 0x48 &&
          writes[3][3] == 0 && writes[4][2] == 0x76);
    puts("PASS explicit IMU_BIAS_CAL only, UART1 DMA nonblocking 20 s, exit error retry, busy/readback, stationary pose retained");
}

static void test_double_reference(void)
{
    const double d2r = 3.14159265358979323846 / 180.0;
    double worst = 0.0, worst_p = 0.0;
    unsigned pass, i;
    uint32_t rng = 42U;
    for (pass = 0U; pass < 16U; ++pass)
    {
        double p00 = 1e-7, p01 = 0.0, p11 = 3.05e-6, p52 = 0.04;
        double theta = 0, rate = 0, gz = 0.0;
        reset_drift();
        filter.gyro_code = -2;
        for (i = 1U; i <= 400U; ++i)
        {
            double dt, y, nu, s, k0, k1, kg, u, err;
            uint32_t ms;
            rng = rng * 1664525U + 1013904223U;
            ms = i == 1U ? 200U : 1U + (rng >> 24) % 250U;
            dt = (double)ms * 0.001;
            y = (pass & 1U ? -0.15 : 0.15) * d2r * dt;
            y += ((double)(rng & 255U) - 127.5) * 0.00001 * d2r;
            theta += rate * dt;
            p00 = p00 + 2 * dt * p01 + dt * dt * p11 + 6.85e-8 * dt;
            p01 += dt * p11;
            p11 += 4.87e-9 * dt;
            p52 += 1e-5 * dt;
            eskf_predict(ms);
            nu = y - rate * dt;
            s = p00 + 2.74e-7;
            k0 = p00 / s;
            k1 = p01 / s;
            u = 1.0 - k0;
            theta += k0 * nu;
            rate += k1 * nu;
            p00 = u * u * p00 + k0 * k0 * 2.74e-7;
            p11 = fmax(1e-11, p11 - k1 * p01);
            p01 *= u;
            kg = p52 / (p52 + 0.04);
            gz += kg * (-0.1220703125 - gz);
            p52 *= (1.0 - kg);
            ++gyro_serial;
            eskf_update((int32_t)lround(nu / (d2r * 360.0 / 4294967296.0)));
            filter.correction = filter.theta;
            publish_drift();
            assert_covariance();
            err = fabs((double)imu_para.b_53 - rate) / d2r;
            if (err > worst) worst = err;
            err = fmax(fabs(((double)filter.p00 * 1.0e-14) - p00), fmax(fabs(((double)filter.p01 * 1.0e-14) - p01), fabs(((double)filter.p11 * 1.0e-14) - p11)));
            if (err > worst_p) worst_p = err;
            CHECK(fabs(((double)(int32_t)filter.correction * PI_D / 2147483648.0) - theta) / d2r < 0.001);
            CHECK(fabs((double)imu_para.gyro_z_bias_dps - gz) < 0.0001);
        }
    }
    CHECK(worst < 0.0001 && worst_p < 1.0e-11);
    /* A long motion horizon exercises covariance dynamic range and re-lock. */
    reset_drift();
    for (i = 0U; i < 345600U; ++i)
    {
        eskf_predict(250U);
        publish_drift();
        assert_covariance();
    }
    filter.p00 = OPS9_P0_THETA;
    filter.p01 = 0U;
    eskf_predict(200U);
    eskf_update((int32_t)(0.1f * OPS9_RAD_PER_DEG / RAD_PER_PHASE));
    publish_drift();
    assert_covariance();
    printf("PASS double reference: 6400 updates max b53 error %.8f deg/s, max |dP| %.3g, 24 h synthetic SPD\n",
           worst, worst_p);
}

