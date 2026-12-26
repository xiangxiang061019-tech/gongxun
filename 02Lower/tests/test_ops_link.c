#include "ops/ops_link.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

UART_HandleTypeDef huart2;
static uint32_t tick, irq_mask, checks;
static uint8_t *rx_dma, *tx_dma;
static uint16_t rx_size, rx_write;
static HAL_StatusTypeDef rx_result, tx_result, abort_rx_result, abort_tx_result;
static unsigned tx_count, abort_rx_count, abort_tx_count, rx_start_count;
static char tx_log[256][16];
#define CHECK(c) do { checks++; if (!(c)) { fprintf(stderr, "FAIL %d: %s\n", __LINE__, #c); exit(1); } } while (0)

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1U; }
void __set_PRIMASK(uint32_t m) { irq_mask = m; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u, uint8_t *b, uint16_t n)
{
    CHECK(u == &huart2); rx_start_count++;
    if (rx_result == HAL_OK) { rx_dma = b; rx_size = n; rx_write = 0U; }
    return rx_result;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u, uint8_t *b, uint16_t n)
{
    CHECK(u == &huart2); CHECK(n < 16U);
    if (tx_result == HAL_OK)
    {
        CHECK(tx_count < 256U);
        memcpy(tx_log[tx_count], b, n); tx_log[tx_count++][n] = '\0'; tx_dma = b;
    }
    return tx_result;
}
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *u)
{
    CHECK(u == &huart2);
    abort_rx_count++;
    if (abort_rx_result == HAL_OK) ops_link_rx_aborted();
    return abort_rx_result;
}
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *u)
{
    CHECK(u == &huart2);
    abort_tx_count++;
    if (abort_tx_result == HAL_OK) ops_link_tx_aborted();
    return abort_tx_result;
}

static uint8_t checksum(const char *s)
{
    uint8_t c = 255U; unsigned b;
    while (*s != '\0')
    {
        c ^= (uint8_t)*s++;
        for (b = 0U; b < 8U; ++b) c = (uint8_t)((c >> 1U) ^ ((c & 1U) != 0U ? 0x8CU : 0U));
    }
    return c;
}
static void feed_n(const char *s, size_t n)
{
    size_t i;
    for (i = 0U; i < n; ++i)
    {
        rx_dma[rx_write++] = (uint8_t)s[i];
        if (rx_write == rx_size / 2U) ops_link_rx_event(rx_write);
        if (rx_write == rx_size) { ops_link_rx_event(rx_size); rx_write = 0U; }
    }
    if (rx_write != 0U) ops_link_rx_event(rx_write);
}
static void feed(const char *s) { feed_n(s, strlen(s)); }
static void payload(const char *s)
{
    char frame[192];
    (void)snprintf(frame, sizeof(frame), "%s,C=%03u\r\n", s, (unsigned)checksum(s));
    feed(frame);
}
static void pose(uint32_t n)
{
    char s[128];
    (void)snprintf(s, sizeof(s), "X=12.3,Y=-4.5,A=720.1,N=%lu", (unsigned long)n);
    payload(s);
}
static ops_pose_t snapshot(void)
{
    ops_pose_t p; ops_link_get_pose(&p, tick); return p;
}
static void fresh(uint32_t n)
{
    pose(n); feed("STATE=RUNNING,N=1,TX=1,DROP=0,CANCEL=0,ERR=0,RXOV=0,Q=0,IMU=1,HW_CAL=0\r\n");
    ops_link_tx_complete();
    ops_link_poll();
    ops_link_tx_complete();
}
static void init_at(uint32_t t)
{
    tick = t; irq_mask = 0U; huart2.ErrorCode = 0U;
    rx_result = tx_result = abort_rx_result = abort_tx_result = HAL_OK;
    rx_dma = tx_dma = NULL;
    tx_count = abort_rx_count = abort_tx_count = rx_start_count = 0U;
    memset(tx_log, 0, sizeof(tx_log));
    ops_link_init(); CHECK(rx_size == 256U); CHECK(irq_mask == 0U);
}
static void boot_at(uint32_t t)
{
    init_at(t);
    ops_link_poll(); CHECK(tx_count == 1U); CHECK(strcmp(tx_log[0], "STOP\r\n") == 0);
    ops_link_tx_complete(); ops_link_poll(); CHECK(tx_count == 2U); CHECK(strcmp(tx_log[1], "START\r\n") == 0);
    ops_link_tx_complete(); ops_link_poll();
    feed("OK,READY\r\n"); ops_link_poll(); CHECK(snapshot().ready == 1U); CHECK(snapshot().valid == 0U);
}

static void test_boot_and_health(void)
{
    ops_pose_t p;
    boot_at(1000U); fresh(1U); p = snapshot();
    CHECK(p.valid == 1U && p.ready == 1U); CHECK(p.generation == 2U);
    CHECK(fabsf(p.x_mm - 12.3f) < 0.001f && fabsf(p.y_mm + 4.5f) < 0.001f);
    CHECK(fabsf(p.yaw_deg - 720.1f) < 0.001f && p.sequence == 1U);
    tick = 1200U; CHECK(snapshot().valid == 1U);
    tick = 1201U; CHECK(snapshot().valid == 0U);
    tick = 1201U; feed("STATE=RUNNING,IMU=1\r\n"); ops_link_poll(); ops_link_tx_complete();
    tick = 1250U; fresh(2U);
    tick = 1550U; pose(3U); feed("STATE=RUNNING,IMU=1\r\n"); ops_link_tx_complete(); ops_link_poll();
    CHECK(snapshot().valid == 1U);
    /* Independent STATUS age boundary without a pose gap. */
    tick = 1700U; pose(4U); ops_link_tx_complete(); ops_link_poll(); ops_link_tx_complete();
    tick = 1850U; pose(5U); ops_link_poll(); ops_link_tx_complete(); CHECK(snapshot().valid == 1U);
    tick = 1851U; CHECK(snapshot().valid == 0U);
    feed("STATE=RUNNING,IMU=0\r\n"); ops_link_poll(); CHECK(snapshot().valid == 0U);
    tick = 1900U; fresh(6U); CHECK(snapshot().valid == 1U);
    feed("STATE=RUNNING,IMU=1,IMU=0\r\n"); ops_link_poll(); CHECK(snapshot().valid == 1U);
    tick = 2201U; pose(7U); ops_link_tx_complete(); ops_link_poll(); CHECK(snapshot().valid == 0U);
    puts("PASS boot, coordinate map, pose/status freshness and IMU health gate");
}

static void test_parser(void)
{
    char s[512]; uint32_t gen; size_t i;
    boot_at(10U); fresh(7U);
    tick = 11U; pose(7U); ops_link_poll(); CHECK(snapshot().last_pose_ms == 10U);
    payload("X=nan,Y=0.0,A=0.0,N=8"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    payload("X=inf,Y=0.0,A=0.0,N=8"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    payload("X=1000000.1,Y=0.0,A=0.0,N=8"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    payload("X=1e2,Y=0.0,A=0.0,N=8"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    payload("X=1.00,Y=0.0,A=0.0,N=8"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    payload("X=1.0,Y=0.0,A=0.0,N=4294967296"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    feed("X=1.0,Y=2.0,A=3.0,N=8,C=999\r\n"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    feed("X=1.0,Y=2.0,A=3.0,N=8,C=001\r\n"); ops_link_poll(); CHECK(snapshot().sequence == 7U);
    memset(s, 'Z', 300U); s[300] = '\r'; s[301] = '\n'; s[302] = '\0'; feed(s); pose(8U); ops_link_poll();
    CHECK(snapshot().sequence == 8U);
    (void)snprintf(s, sizeof(s), "%s,C=%03u\r\n", "X=1.234,Y=2.345,A=-3.456,N=9", (unsigned)checksum("X=1.234,Y=2.345,A=-3.456,N=9"));
    for (i = 0U; i < strlen(s); ++i) { feed_n(s + i, 1U); ops_link_poll(); }
    CHECK(snapshot().sequence == 9U); CHECK(fabsf(snapshot().x_mm - 1.234f) < 0.001f);
    gen = snapshot().generation; pose(8U); ops_link_poll();
    CHECK(snapshot().valid == 0U && snapshot().ready == 0U); CHECK(snapshot().generation == gen + 1U);
    fresh(1U); CHECK(snapshot().valid == 1U);
    gen = snapshot().generation; feed("STATE=WAIT,IMU=1\r\n"); ops_link_poll();
    CHECK(snapshot().generation == gen + 1U && snapshot().ready == 0U);
    feed("STATE=WAIT,IMU=1\r\n"); ops_link_poll(); CHECK(snapshot().generation == gen + 1U);
    feed("OK,READY\r\n"); ops_link_poll(); fresh(UINT32_MAX); tick++; fresh(0U);
    CHECK(snapshot().valid == 1U && snapshot().sequence == 0U);
    puts("PASS strict CRC/number/sequence parser, fragmentation, wrap, oversize and session generations");
}

static void test_dma_and_recovery(void)
{
    char noise[1100]; uint32_t gen; unsigned sends;
    boot_at(100U); fresh(1U); gen = snapshot().generation;
    ops_link_rx_event(rx_write); ops_link_poll(); CHECK(snapshot().generation == gen);
    huart2.ErrorCode = HAL_UART_ERROR_DMA; ops_link_uart_error();
    CHECK(snapshot().valid == 0U && snapshot().ready == 0U); ops_link_poll();
    CHECK(abort_rx_count == 1U && snapshot().generation == gen + 1U);
    sends = tx_count; fresh(2U); CHECK(snapshot().valid == 1U);
    tick += 101U; ops_link_poll(); CHECK(tx_count == sends + 1U); CHECK(strcmp(tx_log[tx_count - 1U], "STATUS\r\n") == 0);
    ops_link_tx_complete(); ops_link_poll();
    memset(noise, 'a', sizeof(noise)); feed_n(noise, sizeof(noise));
    CHECK(snapshot().valid == 0U); gen = snapshot().generation; ops_link_poll();
    CHECK(snapshot().generation == gen + 1U); CHECK(abort_rx_count == 2U);
    fresh(3U); CHECK(snapshot().valid == 1U);
    ops_link_rx_event(257U); CHECK(snapshot().valid == 0U); ops_link_poll();
    CHECK(abort_rx_count == 3U);
    fresh(4U); CHECK(snapshot().valid == 1U);
    tick += 201U; pose(5U); tick += 201U; ops_link_poll(); CHECK(snapshot().valid == 0U);
    puts("PASS circular DMA duplicate/wrap, overflow/error immediate invalidation and receipt-time freshness");
}

static void test_tx_and_time_wrap(void)
{
    unsigned n; uint32_t gen;
    init_at(0U); tx_result = HAL_BUSY;
    ops_link_poll(); tick = 99U; ops_link_poll(); CHECK(tx_count == 0U);
    tx_result = HAL_OK; ops_link_poll(); CHECK(tx_count == 1U);
    CHECK(memcmp(tx_dma, "STOP\r\n", 6U) == 0); gen = snapshot().generation;
    tick = 198U; ops_link_poll(); CHECK(tx_count == 1U && abort_tx_count == 0U);
    tick = 199U; ops_link_poll(); CHECK(snapshot().generation == gen + 1U);
    abort_tx_result = HAL_ERROR; ops_link_poll(); CHECK(tx_count == 1U);
    CHECK(memcmp(tx_dma, "STOP\r\n", 6U) == 0);
    abort_tx_result = HAL_OK; ops_link_poll(); CHECK(tx_count == 2U);
    CHECK(strcmp(tx_log[1], "STATUS\r\n") == 0); /* Never a second STOP or START. */
    boot_at(UINT32_MAX - 100U); fresh(UINT32_MAX);
    tick = 50U; CHECK(snapshot().valid == 1U); pose(0U); ops_link_poll(); CHECK(snapshot().sequence == 0U);
    init_at(0U); ops_link_poll(); ops_link_tx_complete(); ops_link_poll(); ops_link_tx_complete(); ops_link_poll();
    tick = 14999U; feed("OK,CALIBRATING\r\n"); ops_link_poll(); gen = snapshot().generation;
    tick = 15000U; ops_link_poll(); CHECK(snapshot().generation == gen + 1U && snapshot().valid == 0U);
    n = tx_count; ops_link_tx_complete(); tick += 100U; ops_link_poll();
    CHECK(tx_count == n + 1U && strcmp(tx_log[n], "STATUS\r\n") == 0);
    puts("PASS DMA buffer ownership, BUSY/timeout/abort, one-time boot commands, boot deadline and tick wrap");
}

static void test_brief_health_loss(void)
{
    uint32_t gen;
    boot_at(100U); fresh(10U); gen = snapshot().generation;
    tick = 101U; feed("STATE=RUNNING,IMU=0\r\n"); ops_link_poll();
    CHECK(snapshot().generation == gen + 1U && snapshot().valid == 0U);
    tick = 102U; fresh(11U);
    CHECK(snapshot().generation == gen + 1U && snapshot().valid == 1U);
    tick = 302U; fresh(12U); CHECK(snapshot().generation == gen + 1U);
    tick = 503U; fresh(13U); CHECK(snapshot().generation == gen + 2U && snapshot().valid == 1U);
    /* Keep pose within 200 ms while allowing STATUS to cross 300 ms. */
    tick = 653U; pose(14U); ops_link_tx_complete(); ops_link_poll(); ops_link_tx_complete();
    tick = 803U; pose(15U); ops_link_poll(); ops_link_tx_complete(); CHECK(snapshot().valid == 1U);
    tick = 804U; feed("STATE=RUNNING,IMU=1\r\n"); ops_link_poll();
    CHECK(snapshot().generation == gen + 3U && snapshot().valid == 0U);
    fresh(16U); CHECK(snapshot().generation == gen + 3U && snapshot().valid == 1U);
    /* Failed receive restarts are rate limited, with no implicit new origin. */
    ops_link_uart_error(); rx_result = HAL_ERROR; ops_link_poll();
    CHECK(snapshot().valid == 0U); gen = rx_start_count;
    tick += 999U; ops_link_poll(); CHECK(rx_start_count == gen);
    rx_result = HAL_OK; tick++; ops_link_tx_complete(); ops_link_poll();
    CHECK(rx_start_count == gen + 1U && snapshot().valid == 0U);
    puts("PASS generation latches brief IMU loss, pose/status timeout recovery and failed DMA restart pacing");
}

static void test_start_gate_and_snapshot_clock(void)
{
    ops_pose_t p;
    init_at(100U);
    pose(1U); feed("STATE=RUNNING,IMU=1\r\nOK,READY\r\n"); ops_link_poll();
    CHECK(snapshot().ready == 0U && tx_count == 1U);
    CHECK(strcmp(tx_log[0], "STOP\r\n") == 0);
    feed("STATE=RUNNING,IMU=1\r\nOK,READY\r\n"); ops_link_poll(); CHECK(tx_count == 1U);
    ops_link_tx_complete(); ops_link_poll();
    CHECK(tx_count == 2U && strcmp(tx_log[1], "START\r\n") == 0);
    /* While START owns DMA, a subsequent STATUS can recover a lost READY. */
    tick = 101U; fresh(2U); CHECK(snapshot().valid == 1U);
    ops_link_get_pose(&p, 100U); CHECK(p.valid == 1U && p.last_pose_ms == 101U);

    init_at(200U);
    ops_link_poll();
    ops_link_tx_complete(); ops_link_poll();
    ops_link_tx_complete(); ops_link_poll();
    feed("STATE=ERROR,IMU=1\r\n"); ops_link_poll();
    CHECK(!snapshot().ready); /* Initial STOP/START is still in progress. */
    tick++;
    feed("OK,READY\r\n"); ops_link_poll();
    fresh(3U); CHECK(snapshot().valid);
    puts("PASS old RUNNING/READY cannot skip STOP/START and atomic snapshot re-samples caller time");
}

static void test_aligned_ops_pose_fault(void)
{
    uint32_t generation;
    unsigned before_fault;

    boot_at(10000U);
    fresh(40U);
    generation = snapshot().generation;
    tick += 120U;
    fresh(46U); /* OPS9 can skip nominal slots while waiting for heading. */
    CHECK(snapshot().valid && snapshot().sequence == 46U);
    CHECK(snapshot().generation == generation);

    CHECK(ops_link_queue_command("START", 5U));
    before_fault = tx_count;
    tick++;
    feed("STATE=ERROR,N=46,TX=2,DROP=5,CANCEL=1,ERR=0,RXOV=0,Q=0,IMU=1,HW_CAL=0\r\n");
    ops_link_poll();
    CHECK(!snapshot().valid && !snapshot().ready && snapshot().generation == generation + 1U);
    CHECK(tx_count == before_fault); /* The START queued before the fault was retired. */

    tick++;
    feed("OK,READY\r\n");
    fresh(47U);
    CHECK(!snapshot().valid && !snapshot().ready);
    for (unsigned i = 0; i < 3U; ++i)
    {
        tick += 10000U;
        feed("STATE=ERROR,IMU=1\r\n");
        ops_link_poll();
        if (tx_count > before_fault) ops_link_tx_complete();
        CHECK(!snapshot().ready);
    }
    CHECK(tx_count > before_fault);
    for (unsigned i = before_fault; i < tx_count; ++i)
        CHECK(strcmp(tx_log[i], "STATUS\r\n") == 0);

    /* The local UART can recover without restarting the remote origin. */
    ops_link_uart_error();
    ops_link_poll();
    CHECK(!snapshot().ready);
    CHECK(ops_link_queue_command("sTaRt", 5U));
    ops_link_tx_complete();
    ops_link_poll();
    CHECK(strcmp(tx_log[tx_count - 1U], "sTaRt\r\n") == 0);
    feed("OK,READY\r\n"); /* Timestamp no later than the new command. */
    ops_link_poll();
    CHECK(!snapshot().ready);
    tick++;
    feed("STATE=RUNNING,IMU=1\r\n");
    ops_link_poll();
    CHECK(!snapshot().ready);
    tick++;
    feed("OK,READY\r\n");
    ops_link_poll();
    CHECK(snapshot().ready && !snapshot().valid);
    tick += 20U;
    fresh(52U);
    CHECK(snapshot().ready && snapshot().valid && snapshot().sequence == 52U);
    puts("PASS OPS9 skipped slots, pose fault latch, no auto-START and explicit READY recovery");
}

static void test_ops_forwarding(void)
{
    char line[64];
    init_at(100U);
    /* 先把启动序列走完：STOP -> START -> OK,READY */
    ops_link_poll();
    CHECK(tx_count == 1U && strcmp(tx_log[0], "STOP\r\n") == 0);
    ops_link_tx_complete(); ops_link_poll();
    CHECK(tx_count == 2U && strcmp(tx_log[1], "START\r\n") == 0);
    ops_link_tx_complete(); feed("OK,READY\r\n"); ops_link_poll();
    while (ops_link_take_line(line, sizeof(line)) != 0U) { }   /* 清掉启动阶段的行 */
    /* 上行转发：收到的一整行应能原样取出 */
    tick = 120U;
    pose(21U);
    ops_link_poll();
    CHECK(ops_link_take_line(line, sizeof(line)) == 1U && strncmp(line, "X=12.3", 6) == 0);
    /* Preserve sequence and STATUS order even if several lines are parsed in one poll. */
    tick = 140U;
    pose(22U);
    feed("STATE=RUNNING,IMU=1\r\n");
    tick = 160U;
    pose(23U);
    ops_link_poll();
    CHECK(ops_link_take_line(line, sizeof(line)) == 1U && strstr(line, ",N=22,") != NULL);
    CHECK(ops_link_take_line(line, sizeof(line)) == 1U && strncmp(line, "STATE=", 6) == 0);
    CHECK(ops_link_take_line(line, sizeof(line)) == 1U && strstr(line, ",N=23,") != NULL);
    CHECK(ops_link_take_line(line, sizeof(line)) == 0U);
    /* 下行透传：命令入队后由 service_tx 补 CRLF 发出 */
    CHECK(ops_link_queue_command("IMUCAL", 6U) == 1U);
    ops_link_poll();
    CHECK(tx_count == 3U && strcmp(tx_log[2], "IMUCAL\r\n") == 0);
    /* 非可打印字节与超长命令一律拒收 */
    CHECK(ops_link_queue_command("A\tB", 3U) == 0U);
    CHECK(ops_link_queue_command("1234567890123456789012345678901", 31U) == 0U);
    puts("PASS OPS forwarding preserves consecutive pose sequences and command pass-through");
}

static void test_dma_arrival_time(void)
{
    boot_at(1000U);
    fresh(1U);
    tick=1016U;
    pose(2U);
    tick=1022U;
    ops_link_rx_event(rx_write); /* duplicate IDLE after HT */
    ops_link_poll();
    CHECK(snapshot().last_pose_ms==1016U && snapshot().sequence==2U);
    char buf[150];
    const char *one="X=1.0,Y=0.0,A=0.0,N=3", *two="X=2.0,Y=0.0,A=0.0,N=4";
    snprintf(buf,sizeof(buf),"%s,C=%03u\r\n%s,C=%03u\r\n",one,
             (unsigned)checksum(one),two,(unsigned)checksum(two));
    tick=1060U;
    feed(buf); /* one idle event may cover more than one completed line */
    tick=1069U;
    ops_link_poll();
    CHECK(snapshot().sequence==4U && snapshot().last_pose_ms==1060U);
    tick=1073U;
    pose(4U);
    ops_link_poll();
    CHECK(snapshot().last_pose_ms==1060U);
}

int main(void)
{
    test_dma_arrival_time();
    test_boot_and_health(); test_parser(); test_dma_and_recovery(); test_tx_and_time_wrap(); test_brief_health_loss();
    test_start_gate_and_snapshot_clock(); test_aligned_ops_pose_fault(); test_ops_forwarding();
    printf("PASS ops_link: %lu checks\n", (unsigned long)checks); return 0;
}
