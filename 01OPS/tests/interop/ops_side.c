/* Reuse exactly the normal OPS session fixture, with a separate F429 TU. */
#define main local_regression
#include "../test_app.c"
#undef main

void board_start(void)
{
    boot(0, 2);
    stationary(900, 0, 0);
    sensors(0, 0);
    run_tick(10);
}

void board_in(const uint8_t *pkt)
{
    push(LINK, pkt, 38);
    run_tick(1);
}

unsigned board_out(uint8_t *buf)
{
    if (!in_flight) return 0;
    const uint8_t *f = front();
    unsigned n = read16(f + 6)+10U;
    memcpy(buf, f, n);
    finish(LINK, 1);
    return n;
}

unsigned ops_encode(uint8_t *bytes, uint8_t kind, uint16_t seq, const uint8_t *payload)
{
    return Ops_pack(bytes, kind, seq, payload);
}

void ops_decode(const uint8_t *bytes, uint16_t seq, const uint8_t *payload)
{
    ops_parser_t s = {0};
    ops_request_t r;
    for (unsigned i = 0; i < 38; ++i) CHECK(Ops_feed(&s, bytes[i], &r) == (i == 37U));
    CHECK(r.seq == seq && !memcmp(&r.data, payload, sizeof(r.data)));
}
