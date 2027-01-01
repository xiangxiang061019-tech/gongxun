#include "ops_link.h"
#include "app_config.h"
#include "usart.h"

/* DMA owns the oldest frame until TC. The foreground is the sole
 * producer. Only its final publish races with the completion IRQ. */
#define TX_SLOTS 4U
#define SLOT_SIZE 48U
/* A 128-command burst occupies ~106 ms. An origin change returns
 * 80 bytes per 38 received, leaving up to 67 queued at that point. */
#define REQ_SLOTS 80U
_Static_assert(sizeof(ops_request_t) == 30U && REQ_SLOTS < 256U, "request queue budget");
_Static_assert(OPS_ACK_BYTES < SLOT_SIZE && OPS_POSE_BYTES < SLOT_SIZE, "slot size");
static uint8_t tx_queue[TX_SLOTS][SLOT_SIZE];
static volatile uint8_t in_flight, tx_read, retries;
static uint8_t tx_write;
static uint16_t tx_seq;
static ops_parser_t parser;
static ops_request_t requests[REQ_SLOTS];
static uint8_t req_read, req_write, req_count;
static uint32_t last_byte;
volatile uint32_t link_rx_overflow, link_tx_failed;

void Link_init(void)
{
    in_flight = tx_read = tx_write = retries = 0U;
    tx_seq = 0U;
    req_count = req_read = req_write = 0U;
    parser = (ops_parser_t){0};
    link_rx_overflow = link_tx_failed = 0U;
}

void Link_discard_rx(void)
{
    Serial_reset_rx(LINK);
    parser.used = 0U;
}

void Link_poll(uint32_t now)
{
    uint8_t bytes[OPS9_LINK_DMA_SIZE];
    int i, count;
    Serial_tx_watchdog(LINK, now);
    count = Serial_take(LINK, bytes);
    if (count < 0 || now - last_byte > 20U) parser.used = 0U;
    if (count > 0) last_byte = now;
    for (i = 0; i < count; ++i)
    {
        ops_request_t r;
        if (!Ops_feed(&parser, bytes[i], &r)) continue;
        if (req_count == REQ_SLOTS)
        {
            ++link_rx_overflow; /* Never run an unacknowledgeable command. */
            continue;
        }
        requests[req_write] = r;
        if (++req_write == REQ_SLOTS) req_write = 0U;
        ++req_count;
    }
}

const ops_request_t *Link_next(void)
{
    const ops_request_t *r;
    if (!req_count) return NULL;
    r = &requests[req_read];
    if (++req_read == REQ_SLOTS) req_read = 0U;
    --req_count;
    return r;
}

uint8_t Link_free(void) { return (uint8_t)(TX_SLOTS - in_flight); }

static void start_head(void)
{
    uint8_t *slot = tx_queue[tx_read];
    Serial_tx_start(LINK, slot, slot[SLOT_SIZE - 1U]);
}

void Link_queue(uint8_t type, const void *payload)
{
    uint8_t *slot = tx_queue[tx_write];
    uint32_t mask;
    slot[SLOT_SIZE - 1U] = Ops_pack(slot, type, tx_seq++, payload);
    tx_write = (uint8_t)((tx_write + 1U) % TX_SLOTS);
    mask = Serial_lock();
    if (++in_flight == 1U) start_head();
    Serial_unlock(mask);
}

void Link_tx_complete(uint8_t ok)
{
    if (!in_flight) return;
    if (ok || ++retries >= 3U)
    {
        if (!ok) ++link_tx_failed;
        tx_read = (uint8_t)((tx_read + 1U) % TX_SLOTS);
        --in_flight;
        retries = 0U;
    }
    if (in_flight) start_head();
}
