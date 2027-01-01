/* Compile with the actual peer codec and peer session. Only the physical
 * transport, scheduler and chassis commit notification are simulated. */
#include "ops/ops_link.h"
#include "rk/rk_link.h"
#include "system/uart_dma.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "peer failure L%d: %s\n", __LINE__, #c); exit(1); } } while (0)

extern uint32_t clock_ms;
extern void board_start(void);
extern void board_in(const uint8_t *);
extern unsigned board_out(uint8_t *);
extern unsigned ops_encode(uint8_t *, uint8_t, uint16_t, const uint8_t *);
extern void ops_decode(const uint8_t *, uint16_t, const uint8_t *);

int huart2;
static uint8_t down[38], up[42], expected[32];
static unsigned sent, got, pos, len, completed;
static uint16_t request_id, wire_seq;
static int32_t last_epoch;
uint32_t HAL_GetTick(void) { return clock_ms; }
void rx_open(rx_dma_t *rx, int *u, uint8_t *b, uint16_t n)
{ (void)rx; CHECK(u == &huart2 && n == 256U && b); }
void rx_event(rx_dma_t *rx, uint16_t n) { (void)rx; (void)n; }
void rx_service(rx_dma_t *rx, uint32_t now) { (void)rx; CHECK(now == clock_ms); }
int rx_pop(rx_dma_t *rx, uint8_t *b, uint32_t *ms)
{
    (void)rx;
    if (pos == len) return 0;
    *b = up[pos++];
    *ms = clock_ms;
    return 1;
}
void tx_open(tx_dma_t *tx, int *u, uint8_t *b)
{ (void)tx; CHECK(u == &huart2 && b); }
uint8_t tx_ready(tx_dma_t *tx, uint32_t now)
{ CHECK(now == clock_ms); return !tx->busy; }
uint8_t tx_send(tx_dma_t *tx, const uint8_t *data, uint16_t n, uint32_t now)
{
    (void)tx;
    CHECK(now == clock_ms && n == sizeof(down) && !sent && data[3] == OPS_CMD);
    memcpy(down, data, n);
    ++sent;
    return 1;
}
void complete_ack(unsigned port, uint16_t seq, uint8_t type, uint8_t code, int32_t detail)
{
    CHECK(port == 0 && seq == request_id && type == OPS_CTRL && code == ACK_OK);
    last_epoch = detail;
    ++completed;
}

static void compare_decoded(unsigned port, uint8_t kind, uint16_t seq, const uint8_t *data,
                            uint16_t n, uint32_t ms, uint8_t ok)
{
    (void)port; (void)ms;
    CHECK(ok && kind == got && seq == wire_seq && n == (got == OPS_ACK ? 32U : 28U));
    CHECK(!memcmp(expected, data, n));
    got = 0;
}

static void codecs(void)
{
    const uint8_t kinds[] = {OPS_POSE, OPS_ACK, OPS_CMD};
    parser_t parser = {0};
    uint32_t seed = 73;
    for (unsigned seq = 0; seq < 65536U; ++seq)
    {
        wire_seq = (uint16_t)seq;
        for (unsigned j = 0; j < sizeof(kinds); ++j)
        {
            uint8_t a[42], b[42], kind = kinds[j];
            unsigned n = kind == OPS_ACK ? 32U : 28U;
            for (unsigned k = 0; k < n; ++k)
            {
                seed = seed*1664525U + 1013904223U;
                expected[k] = (uint8_t)(seed >> 24);
            }
            CHECK(ops_encode(a, kind, wire_seq, expected) == n+10U);
            CHECK(r1_encode(b, kind, wire_seq, expected, (uint16_t)n) == n+10U);
            CHECK(!memcmp(a, b, n+10U));
            if (kind == OPS_CMD) ops_decode(b, wire_seq, expected);
            else
            {
                got = kind;
                for (unsigned i = 0; i < n+10U; ++i)
                    r1_feed(&parser, 0, a[i], seq, compare_decoded);
                CHECK(!got);
            }
        }
    }
    puts("PASS peer codecs: 196608 exact frames, 65536 F429->OPS and 131072 OPS->F429 decodes");
}

static void receive_rk(unsigned port, uint8_t kind, uint16_t seq, const uint8_t *p,
                       uint16_t n, uint32_t ms, uint8_t ok)
{
    ops_cmd_t cmd;
    (void)ms;
    CHECK(ok && kind == OPS_CTRL && n == sizeof(cmd) && seq == request_id);
    memcpy(&cmd, p, n);
    CHECK(ops_request(&cmd, port, seq, 1) == ACK_PENDING);
}

static void send_up(unsigned type)
{
    len = board_out(up);
    CHECK(len == (type == OPS_ACK ? 42U : 38U) && up[3] == type);
    pos = 0;
    ops_link_poll();
    CHECK(pos == len && !ops_drops());
}

int main(void)
{
    const unsigned cmds[] = {5,2,1,3,5,4}, epochs[] = {1,2,3,4,4,4};
    parser_t rk = {0};
    uint8_t packet[38];
    ops_sample_t sample;
    codecs();
    board_start();
    ops_link_init();
    send_up(OPS_POSE);
    CHECK(ops_take(&sample) && sample.pose.epoch_id == 1 && sample.pose.flags == 0x9B);
    ops_committed(&sample);
    FILE *in = fopen("rk_frames.bin","rb");
    CHECK(in);
    for (unsigned t = 0; t < 6; ++t)
    {
        request_id = (uint16_t)(65534U+t);
        CHECK(fread(packet, 1, sizeof(packet), in) == sizeof(packet) && packet[8] == cmds[t]);
        for (unsigned j = 0; j < sizeof(packet); ++j)
            r1_feed(&rk, 0, packet[j], clock_ms, receive_rk);
        ops_link_poll();
        CHECK(sent == 1 && !memcmp(down+8, packet+8, 28));
        sent = 0;
        ops_link_tx_complete();
        board_in(down);
        send_up(OPS_ACK);
        ops_ack_t ack;
        memcpy(&ack, up+8, sizeof(ack));
        CHECK(ack.cmd == cmds[t] && !ack.status && ack.epoch_id == epochs[t]);
        if (t == 3) CHECK((ack.flags & 32) && !memcmp(ack.cal, packet+12, 24));
        if (t == 4) CHECK((ack.flags & 32) && ack.cal[4] == 0.125f && ack.cal[5] == -0.0625f);
        if (t == 5) CHECK((ack.flags & 64) && !(ack.flags & 1));
        if (cmds[t] <= 3)
        {
            if (cmds[t] <= 2) CHECK(completed == t && ops_referencing());
            send_up(OPS_POSE);
            CHECK(ops_take(&sample) && sample.pose.epoch_id == epochs[t] && (sample.pose.flags & 3) == 3);
            if (t == 1) CHECK(sample.pose.x_cmm == 12345 && sample.pose.y_cmm == -6789 &&
                              sample.pose.yaw_mdeg == 450123);
            else CHECK(!sample.pose.x_cmm && !sample.pose.y_cmm && !sample.pose.yaw_mdeg);
            if (cmds[t] <= 2) CHECK(completed == t);
            ops_committed(&sample);
        }
        CHECK(!board_out(up) && completed == t+1 && last_epoch == (int32_t)epochs[t]);
        CHECK(!ops_referencing() && !ops_drops());
    }
    CHECK(fgetc(in) == EOF);
    fclose(in);
    puts("PASS peer session: 6 RK requests, 5 opcodes, SET_POSE and ZERO resolved after matching pose commit");
    return 0;
}
