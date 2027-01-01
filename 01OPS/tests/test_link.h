static void golden_bytes(const uint8_t *f, unsigned n, const char *expected)
{
    CHECK(strlen(expected) == n * 2U);
    for (unsigned i = 0; i < n; ++i)
    {
        char pair[3] = {expected[2 * i], expected[2 * i + 1], 0};
        CHECK(f[i] == strtoul(pair, NULL, 16));
    }
    CHECK(reference_crc(f + 2, n - 4) == read16(f + n - 2));
}

static unsigned feed_bytes(ops_parser_t *p, ops_request_t *r, const uint8_t *b, unsigned n)
{
    unsigned hits = 0;
    for (unsigned i = 0; i < n; ++i)
        hits += Ops_feed(p, b[i], r);
    return hits;
}

static void test_golden(void)
{
    uint8_t buf[42], f[38], damaged[38];
    ops_pose_t pose = {12345, 2, 0xBB, {12345, -6789, 90000}, -125, 15, -20, 8};
    ops_ack_t ack = {7, 1, 0, 3, 0xBB, {{1, 1}, {OPS9_PI/4, 3*OPS9_PI/4}, 0, 0}};
    ops_cmd_t zero = {.cmd = ZERO_ORIGIN};
    ops_request_t request;
    ops_parser_t parser1 = {0};
    CHECK(Ops_crc16("123456789", 9) == 0x29B1);
    for (unsigned i = 0; i <= UINT8_MAX; ++i)
        if (i != OPS_CMD && i != OPS_ACK && i != OPS_POSE)
            CHECK(!Ops_pack(buf, (uint8_t)i, 0, &zero));
    golden_bytes(buf, Ops_pack(buf, OPS_POSE, 100, &pose),
        "a55a020164001c00393000000200bb00393000007be5ffff905f010083ff0f00ecff0800cb0e");
    golden_bytes(f, Ops_pack(f, OPS_CMD, 7, &zero),
        "a55a021007001c0001000000000000000000000000000000000000000000000000000000089a");
    golden_bytes(buf, Ops_pack(buf, OPS_ACK, 101, &ack),
        "a55a020265002000070001000300bb000000803f0000803fdb0f493fe4cb164000000000000000004e76");
    for (unsigned cut = 1; cut < sizeof(f); ++cut)
    {
        CHECK(!feed_bytes(&parser1, &request, f, cut));
        CHECK(feed_bytes(&parser1, &request, f + cut, sizeof(f) - cut) == 1);
        CHECK(request.seq == 7 && !memcmp(&request.data, &zero, 28));
        CHECK(!feed_bytes(&parser1, &request, f, cut));
        CHECK(feed_bytes(&parser1, &request, f, sizeof(f)) == 1);
    }
    for (unsigned bit = 0; bit < 8 * sizeof(f); ++bit)
    {
        memcpy(damaged, f, sizeof(f));
        damaged[bit / 8] ^= (uint8_t)(1U << (bit % 8));
        CHECK(!feed_bytes(&parser1, &request, damaged, sizeof(damaged)));
        CHECK(feed_bytes(&parser1, &request, f, sizeof(f)) == 1);
    }
    for (unsigned cut = 0; cut < sizeof(f); ++cut)
    {
        CHECK(!feed_bytes(&parser1, &request, f, cut));
        CHECK(!feed_bytes(&parser1, &request, f + cut + 1, sizeof(f) - cut - 1));
        CHECK(feed_bytes(&parser1, &request, f, sizeof(f)) == 1);
    }
    /* Valid payload may itself contain one or more headers. */
    memcpy(zero.arg, f, 20);
    Ops_pack(f, OPS_CMD, 0x5AA5, &zero);
    CHECK(feed_bytes(&parser1, &request, f, sizeof(f)) == 1);
    CHECK(request.seq == 0x5AA5 && !memcmp(&request.data, &zero, 28));
    for (int k = 0; k < 5; ++k)
    {
        memcpy(damaged, f, sizeof(f));
        damaged[(int[]){1, 2, 3, 6, 7}[k]] ^= 1;
        uint16_t crc = reference_crc(damaged + 2, 34);
        memcpy(damaged + 36, &crc, 2);
        CHECK(!feed_bytes(&parser1, &request, damaged, sizeof(f)));
        CHECK(feed_bytes(&parser1, &request, f, sizeof(f)) == 1);
    }
    puts("PASS golden POSE/CMD/ACK exact bytes, CCITT 29B1, 304 flips, 37 cuts, 38 deletions, embedded sync");
}

static void test_dma(void)
{
    uint8_t b[128], out[128];
    ops_cmd_t get = {.cmd=GET_CAL};
    init_board(UINT32_MAX - 16U, 2, 1);
    uint32_t rng = 931;
    for (unsigned t = 0; t < 50000; ++t)
    {
        serial_port_t port = (t & 1) ? LINK : SENSOR;
        unsigned n = 1 + (rng >> 16) % (hw[port].size - 1U);
        for (unsigned i = 0; i < n; ++i)
        {
            rng = rng * 1664525U + 1013904223U;
            b[i] = (uint8_t)(rng >> 24);
        }
        push(port, b, n);
        if (port == LINK) DMA1_Channel6_IRQHandler();
        else DMA1_Channel5_IRQHandler();
        CHECK(Serial_take(port, out) == (int)n);
        CHECK(!memcmp(b, out, n));
        CHECK(Serial_take(port, out) == 0);
    }
    /* Full lap, transfer error, UART overrun, and exact-wrap handling. */
    for (unsigned i = 0; i < 2; ++i)
    {
        serial_port_t port = (serial_port_t)i;
        Serial_reset_rx(port);
        push(port, b, hw[port].size);
        CHECK(Serial_take(port, out) < 0 && state[i].overruns == 1);
        CHECK(hw[port].rx->CNDTR == hw[port].size);
        push(port, b, 11);
        DMA1->ISR |= hw[port].rx_tc << 2;
        if (i) DMA1_Channel6_IRQHandler(); else DMA1_Channel5_IRQHandler();
        clear_dma_flags();
        CHECK(Serial_take(port, out) < 0);
        push(port, b, 7);
        CHECK(Serial_take(port, out) == 7 && !memcmp(b, out, 7));
        Serial_reset_rx(port);
    }
    basepri = 16;
    Serial_reset_rx(SENSOR);
    CHECK(basepri == 16 && !primask);
    basepri = 0;
    Ops_pack(b, OPS_CMD, 92, &get);
    push(LINK, b, 19);
    run_tick(1);
    CHECK(!in_flight && parser.used == 19);
    USART2->SR = USART_SR_FE | USART_SR_ORE;
    USART2_IRQHandler();
    USART2->SR = 0;
    run_tick(1);
    push(LINK, b + 19, 19);
    run_tick(1);
    CHECK(!in_flight);
    push(LINK, b, 19);
    step_tick(1);
    push(LINK, b + 19, 19);
    run_tick(21);
    CHECK(!in_flight);
    command(92, get);
    run_tick(1);
    uint32_t addr = channels[7].CMAR;
    USART2->SR = USART_SR_NE;
    USART2_IRQHandler();
    USART2->SR = 0;
    run_tick(1);
    CHECK(in_flight == 1 && channels[7].CMAR == addr);
    finish(LINK, 0);
    CHECK(in_flight == 1 && channels[7].CMAR == addr && retries == 1);
    (void)take_ack(92, GET_CAL, OPS_OK);
    command(93, get);
    run_tick(1);
    run_tick(5);
    CHECK(in_flight == 1 && retries == 1);
    finish(LINK, 0);
    finish(LINK, 0);
    CHECK(!in_flight && link_tx_failed == 1);
    (void)transact(get, OPS_OK);
    CHECK(!in_flight);
    puts("PASS CNDTR 50000 mixed drains, sticky TC, wrap, fault reset, nested BASEPRI, TX retry/timeout and RX isolation");
}

static void test_commands(void)
{
    uint8_t b[38];
    ops_cmd_t cmd = {.cmd = ZERO_ORIGIN};
    init_board(20U, 2, 1);
    for (unsigned i = 0; i < 16000U; ++i)
    {
        if (i < 800U) steps(2, -3);
        run_tick(1);
        CHECK(!in_flight && !Control_epoch() && !state[SENSOR].sending);
        CHECK(TIM1->running && TIM2->running);
    }
    (void)transact(cmd, NOT_READY);
    CHECK(transact((ops_cmd_t){.cmd=GET_CAL}, OPS_OK).epoch_id == 0U);
    hwt(0x53U, -19767);
    run_tick(1);
    ops_pose_t p = take_pose();
    CHECK(p.epoch_id == 1 && (p.flags & POSE_VALID) && !(p.flags & GYRO_VALID));
    CHECK(p.position.yaw_mdeg == 0 && p.imu_age_ms == 0 && !state[SENSOR].sending);
    CHECK(transact((ops_cmd_t){.cmd=IMU_BIAS_CAL}, NOT_READY).epoch_id == 1);
    for (unsigned i = 0; i < 6; ++i)
    {
        cmd = (ops_cmd_t){.cmd=(uint8_t)i};
        cmd.reserved = 1; (void)transact(cmd, BAD_PARAM);
        cmd.reserved = 0; cmd.subflags = 2; (void)transact(cmd, BAD_PARAM);
        cmd.subflags = 0;
        if (i == 3) continue;
        for (unsigned j = i == 2 ? 12 : 0; j < 24; ++j)
        {
            cmd.arg[j] = 1;
            (void)transact(cmd, BAD_PARAM);
            cmd.arg[j] = 0;
        }
        cmd.subflags = 1; (void)transact(cmd, BAD_PARAM);
    }
    (void)transact((ops_cmd_t){.cmd=255}, BAD_PARAM);
    CHECK(Control_epoch() == 1U);
    cmd = (ops_cmd_t){.cmd = ZERO_ORIGIN};
    Ops_pack(b, OPS_CMD, 90, &cmd);
    b[37] ^= 1;
    push(LINK, b, sizeof(b)); step_tick(1);
    CHECK(Control_epoch() == 1U && parser.crc_errors == 1U);
    hwt(0x53U, 20000);
    step_tick(1);
    tx_seq = UINT16_MAX;
    command(UINT16_MAX, cmd);
    run_tick(1);
    CHECK(in_flight == 2 && read16(front()+4) == UINT16_MAX);
    CHECK(take_ack(UINT16_MAX, ZERO_ORIGIN, OPS_OK).epoch_id == 2);
    CHECK(read16(front()+4) == 0U);
    p = take_pose();
    CHECK(p.epoch_id == 2 && p.position.yaw_mdeg == 0);
    for (unsigned i = 1; i <= 10; ++i) { run_tick(1); CHECK(in_flight == (i == 10)); }
    CHECK(take_pose().tick_ms == p.tick_ms + 10U);
    for (int sign = -1; sign <= 1; sign += 2)
    {
        hwt(0x52U, sign > 0 ? INT16_MAX : INT16_MIN);
        run_tick(10);
        CHECK(take_pose().gz_cdps == sign * 32767);
    }
    run_tick(66000);
    p = take_pose();
    CHECK(p.imu_age_ms == UINT16_MAX && !(p.flags & (GYRO_VALID|POSE_VALID|IMU_VALID)));
    (void)transact(cmd, NOT_READY);
    puts("PASS boot with no sensor for 16 s, first arbitrary 0x53, parameter guards, seq wrap, early POSE, age/GZ saturation");
}

/* Integer bit clock with preserved fractional byte time. Each burst is
 * back-to-back 8N1. TX line time is debited before releasing DMA slots.
 * No instantaneous 'drain everything' shortcut in this test. */
static void burst_stream(unsigned baud, unsigned groups)
{
    const unsigned burst = 128U, period = 180U;
    const unsigned total = groups * period;
    unsigned received = 0, poses = 0, peak = 0, wire = 0, credit = 0, offered = 0;
    uint16_t expect = 0;
    uint32_t start = UINT32_MAX - total / 2U;
    uint8_t f[38];
    ops_cmd_t get = {.cmd=GET_CAL};
    init_board(start - 1U, 2, 1);
    for (unsigned ms = 0; ms <= total; ++ms)
    {
        credit += baud;
        while (in_flight && credit >= channels[7].CNDTR * 10000U)
        {
            const uint8_t *frame = front();
            credit -= channels[7].CNDTR * 10000U;
            CHECK(read16(frame + 4) == expect++);
            if (frame[3] == OPS_POSE)
            {
                ops_pose_t p = take_pose();
                CHECK(p.tick_ms == start + poses * 10U && p.epoch_id == 1);
                CHECK((p.flags & (POSE_VALID | IMU_VALID | GYRO_VALID)) ==
                      (POSE_VALID | IMU_VALID | GYRO_VALID));
                ++poses;
            }
            else
            {
                (void)take_ack((uint16_t)received++, GET_CAL, OPS_OK);
            }
        }
        if (!in_flight) credit = 0;
        if (ms == total) break;
        if (ms % period == 0U) wire = 0;
        unsigned end = (ms % period + 1U) * baud / 10000U;
        if (end > burst * 38U) end = burst * 38U;
        CHECK(end - wire <= 47U);
        while (wire < end)
        {
            if (wire % 38U == 0U)
                Ops_pack(f, OPS_CMD, (uint16_t)offered++, &get);
            push(LINK, f + wire % 38U, 1U);
            ++wire;
        }
        if (!(ms % 5U)) sensors(0.0, -1);
        run_tick(1U);
        if (req_count > peak) peak = req_count;
        CHECK(!link_rx_overflow && !link_tx_failed && !parser.crc_errors);
    }
    CHECK(!in_flight && !req_count && !parser.used && !state[LINK].overruns);
    CHECK(received == groups * burst && received == offered && poses == total / 10U);
    CHECK(imu_para.frame_count == total / 5U && !state[SENSOR].overruns);
    printf("PASS %u baud 8N1: %u x %u consecutive CMD, %u ACK, %u POSE, %u IMU, peak FIFO %u/%u, 0 loss\n",
           baud, groups, burst, received, poses, imu_para.frame_count, peak, REQ_SLOTS);
}
/* Every accepted request now produces TWO TX frames. Exercise both
 * sequence counters and the nonzero epoch across wrap at line speed. */
static void burst_origins(unsigned baud)
{
    const unsigned burst = 128U, period = 260U, groups = 520U;
    const unsigned total = groups*period;
    unsigned credit = 0, wire = 0, offered = 0, accepted = 0, peak = 0, poses = 0;
    uint16_t expect_seq = 1U, epoch = 1U;
    uint32_t previous_tick;
    uint8_t f[38];
    int awaiting = 0;
    ops_position_t requested = {0};
    boot(0, 2);
    previous_tick = clock_ms;
    for (unsigned ms = 0; ms <= total; ++ms)
    {
        credit += baud;
        while (in_flight && credit >= channels[7].CNDTR * 10000U)
        {
            const uint8_t *frame = front();
            credit -= channels[7].CNDTR * 10000U;
            CHECK(read16(frame+4) == expect_seq++);
            if (frame[3] == OPS_ACK)
            {
                CHECK(!awaiting && accepted < offered);
                uint8_t cmd = (accepted & 1U) ? SET_POSE : ZERO_ORIGIN;
                ops_ack_t ack = take_ack((uint16_t)accepted, cmd, OPS_OK);
                if (!++epoch) epoch = 1;
                CHECK(ack.epoch_id == epoch && (ack.flags & POSE_VALID));
                if (ms > 1000U) CHECK(ack.flags & ZUPT_LOCKED);
                requested = cmd == SET_POSE ?
                    (ops_position_t){(int32_t)accepted,-(int32_t)accepted,720000} : (ops_position_t){0};
                awaiting = 1;
                ++accepted;
            }
            else
            {
                ops_pose_t p = take_pose();
                CHECK(p.epoch_id == epoch && (p.flags & POSE_VALID));
                CHECK(!memcmp(&p.position, &requested, sizeof(requested)));
                CHECK(p.tick_ms > previous_tick && p.tick_ms - previous_tick <= 10U);
                if (!awaiting) CHECK(p.tick_ms == previous_tick+10U);
                previous_tick = p.tick_ms;
                awaiting = 0;
                ++poses;
            }
        }
        if (!in_flight) credit = 0;
        if (ms == total) break;
        if (ms % period == 0) wire = 0;
        unsigned end = (ms%period+1U)*baud/10000U;
        if (end > burst*38U) end = burst*38U;
        while (wire < end)
        {
            if (!(wire%38U))
            {
                ops_cmd_t cmd = {.cmd = (offered & 1U) ? SET_POSE : ZERO_ORIGIN};
                if (cmd.cmd == SET_POSE)
                {
                    ops_position_t set = {(int32_t)offered,-(int32_t)offered,720000};
                    memcpy(cmd.arg, &set, sizeof(set));
                }
                Ops_pack(f, OPS_CMD, (uint16_t)offered++, &cmd);
            }
            push(LINK, f+wire%38U, 1U);
            ++wire;
        }
        if (!(ms % 5U)) sensors(0, 0);
        run_tick(1);
        if (req_count > peak) peak = req_count;
        CHECK(!link_rx_overflow && !link_tx_failed && !parser.crc_errors);
    }
    CHECK(!req_count && !parser.used && !awaiting && !in_flight);
    CHECK(accepted == offered && offered == groups*burst && poses >= accepted);
    CHECK(epoch == 1U+offered%65535U);
    printf("PASS origin bursts %u baud: %u x %u alternating ZERO/SET_POSE, %u ACK, %u POSE, peak FIFO %u/%u, 0 loss\n",
           baud, groups, burst, accepted, poses, peak, REQ_SLOTS);
}
static void test_bursts(void)
{
    burst_stream(460800U, 800U);
    burst_stream(461538U, 800U);
    burst_origins(460800U);
    burst_origins(461538U);
}
