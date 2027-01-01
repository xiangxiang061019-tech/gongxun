/* White-box regression against unmodified production translation units.
 * run_gcc.py additionally compiles every unit separately. */
#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "../App/protocol.c"
#include "../App/encoder.c"
#include "../App/imu.c"
#include "../App/ops9_control.c"
#include "../App/calibration.c"
#include "../App/ops_link.c"
#include "../App/ops9_session.c"
#include "../Core/Src/usart.c"
#include "../Core/Src/stm32f1xx_it.c"

#define PI_D 3.14159265358979323846
#define PULSE_M (0.029 * 2.0 * PI_D / 1024.0)
static unsigned long long checks;
#define CHECK(cond) do { ++checks; if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d tick=%u: %s\n", __FILE__, __LINE__, (unsigned)clock_ms, #cond); \
    exit(1); } } while (0)
USART_TypeDef uart_reg[2];
DMA_Channel_TypeDef channels[8];
DMA_TypeDef channel_flags;
GPIO_TypeDef ports[3];
TIM_TypeDef timers[2];
TIM_HandleTypeDef htim1 = {TIM1}, htim2 = {TIM2};
EXTI_TypeDef exti_reg;
uint32_t clock_ms, primask, basepri;

void Error_Handler(void) { CHECK(0); }
void clear_dma_flags(void)
{
    uint32_t f = DMA1->IFCR;
    for (unsigned bit = 12; bit <= 24; bit += 4)
        if (f & (1U << bit)) f |= 15U << bit;
    DMA1->ISR &= ~f;
    DMA1->IFCR = 0U;
}

static uint8_t pages[2048];
static int unlocked, fail_at, partial_erase, writes_done, erases, fail_unlock, fail_lock;
static uint16_t partial_bits;
static uint32_t flash_status, flash_clears;

void host_flash_clear(uint32_t bits)
{
    CHECK(unlocked && bits == 0x34U && flash_clears == (uint32_t)erases);
    flash_status &= ~bits;
    ++flash_clears;
}

uint8_t *host_flash_page(uint32_t address)
{
    CHECK(address >= CAL_PAGE_A && address < CAL_PAGE_B + CAL_PAGE_SIZE);
    return pages + (address - CAL_PAGE_A);
}
HAL_StatusTypeDef HAL_FLASH_Unlock(void)
{
    CHECK(!unlocked);
    if (fail_unlock) return HAL_ERROR;
    unlocked = 1;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Lock(void)
{
    CHECK(unlocked);
    unlocked = 0;
    return fail_lock ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *page, uint32_t *err)
{
    CHECK(unlocked && page->TypeErase == FLASH_TYPEERASE_PAGES && page->NbPages == 1U);
    CHECK(page->PageAddress == CAL_PAGE_A || page->PageAddress == CAL_PAGE_B);
    CHECK(flash_clears == (uint32_t)erases + 1U && !(flash_status & 0x34U));
    ++erases;
    *err = UINT32_MAX;
    if (partial_erase >= 0)
    {
        memset(host_flash_page(page->PageAddress), 255, (size_t)partial_erase);
        return HAL_ERROR;
    }
    memset(host_flash_page(page->PageAddress), 255, CAL_PAGE_SIZE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t addr, uint64_t data)
{
    uint16_t word = (uint16_t)data;
    uint8_t *p = host_flash_page(addr);
    CHECK(type == FLASH_TYPEPROGRAM_HALFWORD && !(addr & 1U) && data <= UINT16_MAX);
    CHECK(unlocked && p[0] == 255 && p[1] == 255 && addr % CAL_PAGE_SIZE < 36U);
    if (addr % CAL_PAGE_SIZE == 34U)
        CHECK(word == COMMIT && Ops_crc16(p - 34, 32) == read16(p - 2));
    if (writes_done++ == fail_at)
    {
        word |= partial_bits;
        memcpy(p, &word, 2);
        return HAL_ERROR;
    }
    memcpy(p, &word, 2);
    return HAL_OK;
}

static void init_board(uint32_t t, unsigned direction, int blank)
{
    memset(uart_reg, 0, sizeof(uart_reg));
    memset(channels, 0, sizeof(channels));
    memset(timers, 0, sizeof(timers));
    channel_flags = (DMA_TypeDef){0};
    GPIOA->IDR = DIRT1_Pin | DIRT1A11_Pin;
    EXTI->PR = 0;
    basepri = primask = 0;
    fail_unlock = fail_lock = unlocked = writes_done = erases = 0;
    flash_status = 0x34U;
    flash_clears = 0U;
    partial_bits = UINT16_MAX;
    fail_at = partial_erase = -1;
    if (blank) memset(pages, 255, sizeof(pages));
    clock_ms = t;
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    Ops9_init();
    if (direction != 2) Control_init((uint8_t)direction);
    CHECK(TIM1->running && TIM2->running);
    CHECK(USART1->BRR == 625U && USART2->BRR == 78U);
    CHECK(USART1->CR1 == 0x200CU && USART2->CR1 == 0x200CU);
    CHECK((channels[5].CCR & 0xFF) == 0xA9 && (channels[6].CCR & 0xFF) == 0xA9);
    CHECK(channels[5].CNDTR == 64 && channels[6].CNDTR == 128);
    CHECK(channels[4].CCR == 0x9A && channels[7].CCR == 0x9A);
}
static void push(serial_port_t port, const uint8_t *bytes, unsigned n)
{
    const channel_t *h = &hw[port];
    CHECK((h->rx->CCR & DMA_CCR_EN) && (h->uart->CR3 & USART_CR3_DMAR));
    for (unsigned i = 0; i < n; ++i)
    {
        h->data[h->size - h->rx->CNDTR] = bytes[i];
        if (--h->rx->CNDTR == 0)
        {
            h->rx->CNDTR = h->size;
            DMA1->ISR |= h->rx_tc;
        }
        if (h->rx->CNDTR == h->size / 2U) DMA1->ISR |= h->rx_tc << 1;
    }
}
static void make_imu(uint8_t f[11], uint8_t type, int16_t code)
{
    memset(f, 0, 11);
    f[0] = 0x55U;
    f[1] = type;
    memcpy(f + 6, &code, 2);
    f[8] = (uint8_t)clock_ms;
    f[9] = (uint8_t)~f[8];
    for (unsigned i = 0; i < 10; ++i) f[10] = (uint8_t)(f[10] + f[i]);
}
static void hwt(uint8_t type, int16_t code)
{
    uint8_t f[11];
    make_imu(f, type, code);
    push(SENSOR, f, 11);
}
static int16_t yaw_code(double deg)
{
    return (int16_t)lround(fmod(deg, 360.0) * (65536.0 / 360.0));
}
static void sensors(double deg, int16_t rate)
{
    hwt(0x52U, rate);
    hwt(0x53U, yaw_code(deg));
}

static void steps(int32_t a, int32_t b)
{
    int32_t count[2] = {a, b};
    for (unsigned i = 0; i < 2; ++i)
    {
        uint16_t pin = i ? DIRT1A11_Pin : DIRT1_Pin;
        if (!count[i]) continue;
        if (((GPIOA->IDR & pin) != 0U) != (count[i] > 0))
        {
            GPIOA->IDR ^= pin;
            EXTI->PR = pin;
            EXTI15_10_IRQHandler();
            EXTI->PR = 0U;
        }
        timers[i].CNT = (uint16_t)(timers[i].CNT + (uint32_t)abs(count[i]));
    }
}

static void finish(serial_port_t port, int ok)
{
    const channel_t *h = &hw[port];
    CHECK(h->tx->CCR & DMA_CCR_EN);
    h->tx->CNDTR = 0;
    DMA1->ISR |= ok ? h->tx_tc : h->tx_tc << 2;
    if (port == SENSOR) DMA1_Channel4_IRQHandler();
    else DMA1_Channel7_IRQHandler();
    clear_dma_flags();
}
static uint16_t reference_crc(const uint8_t *b, unsigned n)
{
    uint16_t crc = 65535U;
    for (unsigned i = 0; i < n; ++i)
    {
        crc ^= (uint16_t)b[i] << 8;
        for (unsigned k = 0; k < 8; ++k)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

static const uint8_t *front(void)
{
    const uint8_t *f = tx_queue[tx_read];
    unsigned len = read16(f + 6);
    CHECK(in_flight && in_flight <= 4);
    CHECK(channels[7].CMAR == (uint32_t)(uintptr_t)f && channels[7].CCR == 0x9BU);
    CHECK(f[0] == 0xA5 && f[1] == 0x5A && f[2] == 2 && (f[3] == OPS_ACK || f[3] == OPS_POSE));
    CHECK(len == (unsigned)(f[3] == OPS_ACK ? 32 : 28) && channels[7].CNDTR == len + 10U);
    CHECK(reference_crc(f + 2, len + 6) == read16(f + len + 8));
    return f;
}
static ops_pose_t take_pose(void)
{
    ops_pose_t p;
    const uint8_t *f = front();
    CHECK(f[3] == OPS_POSE);
    memcpy(&p, f + 8, sizeof(p));
    finish(LINK, 1);
    return p;
}
static ops_ack_t take_ack(uint16_t seq, uint8_t opcode, uint8_t result)
{
    ops_ack_t ack;
    const uint8_t *f = front();
    CHECK(f[3] == OPS_ACK);
    memcpy(&ack, f + 8, sizeof(ack));
    CHECK(ack.req_seq == seq && ack.cmd == opcode && ack.status == result);
    finish(LINK, 1);
    return ack;
}
static void clear_tx(void)
{
    while (in_flight) { (void)front(); finish(LINK, 1); }
}
static void run_tick(uint32_t dt)
{
    clock_ms += dt;
    Ops9_tick(clock_ms);
    CHECK(!basepri && !primask);
}
static void step_tick(uint32_t dt)
{
    run_tick(dt);
    clear_tx();
}

static void command(uint16_t seq, ops_cmd_t c)
{
    uint8_t f[38];
    CHECK(Ops_pack(f, OPS_CMD, seq, &c) == sizeof(f));
    push(LINK, f, sizeof(f));
}

static ops_ack_t transact(ops_cmd_t c, uint8_t result)
{
    static uint16_t seq = 300;
    ops_ack_t ack;
    ++seq;
    command(seq, c);
    run_tick(1);
    ack = take_ack(seq, c.cmd, result);
    CHECK(ack.epoch_id == Control_epoch() && ack.flags == flags());
    CHECK(!memcmp(Control_get_cal(), &ack.cal, sizeof(ack.cal)));
    if (result == OPS_OK && c.cmd >= ZERO_ORIGIN && c.cmd <= SET_CAL_SAVE)
    {
        ops_pose_t p = take_pose();
        CHECK(p.tick_ms == clock_ms && p.epoch_id == ack.epoch_id && p.flags == ack.flags);
    }
    clear_tx();
    return ack;
}
static void boot(double angle, unsigned direction)
{
    init_board(0U, direction, 1);
    sensors(angle, 0);
    run_tick(1);
    ops_pose_t p = take_pose();
    CHECK(p.epoch_id == 1 && (p.flags & POSE_VALID) && p.tick_ms == clock_ms);
    CHECK(p.position.x_cmm == 0 && p.position.y_cmm == 0 && p.position.yaw_mdeg == 0);
}
static void stationary(unsigned ms, double drift, int16_t rate)
{
    for (unsigned t = 1; t <= ms; ++t)
    {
        if (t % 10 == 0) sensors(drift * t * 0.001, rate);
        step_tick(1);
    }
}
static ops_position_t position(void)
{
    ops_position_t p;
    Control_position(&p);
    return p;
}

#include "test_link.h"
#include "test_navigation.h"
#include "test_imu.h"
#include "test_flash.h"
#include "test_patch.h"

int main(void)
{
    test_golden();
    test_dma();
    test_commands();
    test_bursts();
    test_edges();
    test_axes();
    test_fixed();
    test_lever();
    test_bridge();
    test_bridge_edges();
    test_pose_reset();
    test_zero_control();
    test_imu_gates();
    test_stops();
    test_double_reference();
    test_imu_cal();
    test_flash_recovery();
    test_flash_commands();
    test_rotation_axes();
    test_lever_50_30();
    test_rotated_arcs();
    test_bias_gate();
    test_pp_resets();
    test_tx_abort();
    test_covariance_gap();
    test_sticky_flags();
    printf("PASS OPS-LINK v2 complete: %llu assertions\n", checks);
    return 0;
}
