static void current_cal(const ops9_cal_t *expected, int loaded_from_flash)
{
    ops9_cal_t actual;
    CHECK(Cal_load(&actual) == loaded_from_flash);
    CHECK(!memcmp(&actual, expected, sizeof(actual)));
    CHECK(!unlocked);
}

static void test_flash_recovery(void)
{
    uint8_t old_pages[2048], pristine[2048];
    ops9_cal_t a = defaults, b = defaults, c = defaults;
    a.scale[0] = 1.02f;
    b.lx = -0.14f;
    c.ly = 0.59f;
    init_board(123, 2, 1);
    current_cal(&defaults, 0);
    memcpy(pristine, pages, sizeof(pages));
    /* Blank first write has no older record, so every prefix falls back to defaults. */
    for (int cut = 0; cut < 18; ++cut)
    {
        memcpy(pages, pristine, sizeof(pages));
        fail_at = cut;
        writes_done = 0;
        CHECK(!Cal_store(&a));
        current_cal(&defaults, 0);
    }
    fail_at = -1;
    CHECK(Cal_store(&a));
    current_cal(&a, 1);
    CHECK(Cal_store(&b));
    current_cal(&b, 1);
    record_t r;
    CHECK(latest(&r) == CAL_PAGE_B && r.seq_no == 2U);
    int n = erases;
    CHECK(Cal_store(&b) && erases == n);
    for (int pass = 0; pass < 2; ++pass)
    {
        const ops9_cal_t *old = pass ? &c : &b;
        const ops9_cal_t *next = pass ? &a : &c;
        unsigned live = pass ? 0 : 1024;
        memcpy(old_pages, pages, sizeof(pages));
        for (partial_erase = 0; partial_erase <= 1024; ++partial_erase)
        {
            memcpy(pages, old_pages, sizeof(pages));
            CHECK(!Cal_store(next));
            CHECK(!memcmp(pages+live, old_pages+live, 1024));
            current_cal(old, 1);
        }
        partial_erase = -1;
        for (int cut = 0; cut < 18; ++cut)
        {
            for (unsigned bits = 0; bits <= 16; ++bits)
            {
                memcpy(pages, old_pages, sizeof(pages));
                writes_done = 0;
                fail_at = cut;
                partial_bits = (uint16_t)(0xFFFFU << bits);
                CHECK(!Cal_store(next));
                CHECK(!memcmp(pages+live, old_pages+live, 1024));
                /* A fully encoded commit can survive a lost software status. */
                current_cal((cut == 17 && !(COMMIT ^ (COMMIT | partial_bits))) ? next : old, 1);
            }
        }
        fail_at = -1;
        memcpy(pages, old_pages, sizeof(pages));
        CHECK(Cal_store(next));
        CHECK(!memcmp(pages+live, old_pages+live, 1024));
        current_cal(next, 1);
        for (unsigned bit = 0; bit < 36*8; ++bit)
        {
            unsigned i = 1024U - live + bit/8;
            pages[i] ^= (uint8_t)(1U << (bit%8));
            current_cal(old, 1);
            pages[i] ^= (uint8_t)(1U << (bit%8));
        }
    }
    CHECK(latest(&r) == CAL_PAGE_B && r.seq_no == 4U);
    /* Force the next durable sequence to wrap. */
    memset(pages, 255, sizeof(pages));
    r.seq_no = UINT32_MAX;
    r.crc = Ops_crc16(&r, 32);
    memcpy(pages, &r, sizeof(r));
    CHECK(Cal_store(&b) && latest(&r) == CAL_PAGE_B && r.seq_no == 0);
    current_cal(&b, 1);
    CHECK(Cal_store(&c) && latest(&r) == CAL_PAGE_A && r.seq_no == 1);
    fail_unlock = 1;
    CHECK(!Cal_store(&a));
    current_cal(&c, 1);
    fail_unlock = 0;
    fail_lock = 1;
    CHECK(!Cal_store(&a));
    current_cal(&a, 1);
    puts("PASS A/B both directions: 2050 interrupted erases, 612 halfword cuts, 18 blank cuts, 576 bit corruptions, seq wrap");
}

static ops_cmd_t calibration(ops9_cal_t c, uint8_t save)
{
    ops_cmd_t cmd = {.cmd=SET_CAL_SAVE, .subflags=save};
    memcpy(cmd.arg, &c, sizeof(c));
    return cmd;
}

static void test_flash_commands(void)
{
    ops9_cal_t c = defaults;
    ops_cmd_t cmd;
    ops_ack_t ack;
    uint8_t tail[38], h[11];
    boot(0, 2);
    c.scale[1] = 1.006f;
    c.alpha[0] = 0.742f;
    c.lx = -0.151f;
    c.ly = 0.032f;
    for (unsigned i = 0; i < 6; ++i)
    {
        const uint32_t bad[] = {0x7FC00001U,0x7F800000U,0xFF800000U,0x7F800123U,0x7F7FFFFFU};
        for (unsigned j = 0; j < sizeof(bad)/sizeof(bad[0]); ++j)
        {
            cmd = calibration(c, 1);
            memcpy(cmd.arg + 4*i, &bad[j], 4);
            (void)transact(cmd, BAD_PARAM);
        }
    }
    ops9_cal_t invalid = c;
    invalid.alpha[1] = invalid.alpha[0];
    (void)transact(calibration(invalid, 1), BAD_PARAM);
    invalid = c; invalid.scale[0] = 0;
    (void)transact(calibration(invalid, 0), BAD_PARAM);
    CHECK(!erases && Control_epoch() == 1 && !memcmp(Control_get_cal(), &defaults, sizeof(c)));
    steps(2, -3);
    (void)transact(calibration(c, 1), MOVING);
    (void)transact((ops_cmd_t){.cmd=IMU_BIAS_CAL}, MOVING);
    CHECK(!erases && !imu_para.busy);
    ack = transact(calibration(c, 0), OPS_OK);
    CHECK(ack.epoch_id == 2 && !memcmp(&ack.cal, &c, sizeof(c)) && !(ack.flags & CAL_LOADED_FLASH));
    current_cal(&defaults, 0);
    stationary(1100, 0, 0);
    CHECK(filter.locked);
    steps(1,-1); steps(-1,1);
    (void)transact(calibration(c, 1), MOVING);
    stationary(1100, 0, 0);
    /* A frame on each side of a stall must not become one command or measurement. */
    make_imu(h, 0x53, 1024);
    Ops_pack(tail, OPS_CMD, 52, &(ops_cmd_t){.cmd=ZERO_ORIGIN});
    push(SENSOR, h, 6);
    command(34, calibration(c, 1));
    push(LINK, tail, 15);
    uint32_t frames = imu_para.frame_count;
    run_tick(1);
    ack = take_ack(34, SET_CAL_SAVE, OPS_OK);
    CHECK((ack.flags & CAL_LOADED_FLASH) && ack.epoch_id == 3 && (ack.flags & ZUPT_LOCKED));
    CHECK(take_pose().epoch_id == 3);
    CHECK(!imu_frame_length && !parser.used && channels[5].CNDTR == 64 && channels[6].CNDTR == 128);
    push(SENSOR, h + 6, 5);
    push(LINK, tail + 15, 23);
    step_tick(1);
    CHECK(Control_epoch() == 3 && imu_para.frame_count == frames);
    current_cal(&c, 1);
    CHECK(erases == 1);
    fail_at = writes_done + 9;
    ack = transact(calibration(defaults, 1), FLASH_FAIL);
    CHECK(ack.epoch_id == 3 && !memcmp(&ack.cal, &c, sizeof(c)));
    current_cal(&c, 1);
    CHECK(!parser.used && channels[5].CNDTR == 64 && channels[6].CNDTR == 128);
    init_board(0, 2, 0);
    ack = transact((ops_cmd_t){.cmd=GET_CAL}, OPS_OK);
    CHECK(ack.epoch_id == 0 && (ack.flags & CAL_LOADED_FLASH) && !memcmp(&ack.cal, &c, sizeof(c)));
    sensors(90.0, -2); step_tick(1);
    CHECK(Control_epoch() == 1 && (Control_flags() & CAL_LOADED_FLASH));
    puts("PASS calibration finite/range/determinant, motion interlock, volatile/durable readback, dual DMA flush, rollback and reboot");
}
