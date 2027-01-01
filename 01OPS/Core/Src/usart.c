/* Both UARTs are owned by this driver. No UART HAL state machine is
 * active. RX is sampled at 1 kHz. Only TX completion and errors interrupt. */
#include "usart.h"
#include "app_config.h"
#include "ops_link.h"
#include "imu.h"

#define BAUD_DIV(clk, baud) (((clk) + (baud) / 2U) / (baud))
#define UART_ERRORS (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)
#define RX_IRQ (DMA_CCR_TEIE | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PL_1)
#define TX_IRQ (DMA_CCR_TEIE | DMA_CCR_TCIE | DMA_CCR_MINC | DMA_CCR_DIR)
_Static_assert(BAUD_DIV(36000000U, 460800U) == 0x4EU, "USART2 BRR");
_Static_assert(BAUD_DIV(72000000U, 115200U) == 0x271U, "USART1 BRR");
_Static_assert((OPS9_IMU_DMA_SIZE & (OPS9_IMU_DMA_SIZE - 1U)) == 0U &&
               (OPS9_LINK_DMA_SIZE & (OPS9_LINK_DMA_SIZE - 1U)) == 0U, "ring mask");

typedef struct {
    USART_TypeDef *uart;
    DMA_Channel_TypeDef *rx, *tx;
    volatile uint8_t *data;
    uint16_t size;
    uint32_t rx_tc, tx_tc;
} channel_t;
typedef struct {
    uint16_t cursor;
    volatile uint8_t fault, sending;
    volatile uint32_t tx_tick, rx_errors, overruns, tx_errors;
} serial_state_t;
static volatile uint8_t imu_dma_data[OPS9_IMU_DMA_SIZE];
static volatile uint8_t link_dma_data[OPS9_LINK_DMA_SIZE];
static const channel_t hw[2] = {
    { USART1, DMA1_Channel5, DMA1_Channel4, imu_dma_data, OPS9_IMU_DMA_SIZE,
      DMA_ISR_TCIF5, DMA_ISR_TCIF4 },
    { USART2, DMA1_Channel6, DMA1_Channel7, link_dma_data, OPS9_LINK_DMA_SIZE,
      DMA_ISR_TCIF6, DMA_ISR_TCIF7 }
};
static serial_state_t state[2];

static void pins(GPIO_TypeDef *gpio, uint16_t tx, uint16_t rx)
{
    GPIO_InitTypeDef cfg = {0};
    cfg.Pin = tx;
    cfg.Mode = GPIO_MODE_AF_PP;
    cfg.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(gpio, &cfg);
    cfg.Pin = rx;
    cfg.Mode = GPIO_MODE_INPUT;
    cfg.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(gpio, &cfg);
}

void Serial_reset_rx(serial_port_t port)
{
    const channel_t *h = &hw[port];
    uint32_t mask = Serial_lock();
    h->uart->CR3 &= ~(USART_CR3_DMAR | USART_CR3_EIE);
    h->rx->CCR = 0U;
    DMA1->IFCR = h->rx_tc >> 1; /* CGIFx clears all flags on this channel. */
    (void)h->uart->SR;
    (void)h->uart->DR;
    state[port].cursor = 0U;
    state[port].fault = 0U;
    h->rx->CPAR = (uint32_t)(uintptr_t)&h->uart->DR;
    h->rx->CMAR = (uint32_t)(uintptr_t)h->data;
    h->rx->CNDTR = h->size;
    h->rx->CCR = RX_IRQ | DMA_CCR_EN; /* HTIE and TCIE are both zero. */
    h->uart->CR3 |= USART_CR3_DMAR | USART_CR3_EIE;
    Serial_unlock(mask);
}

static void enable(serial_port_t port, uint32_t brr)
{
    const channel_t *h = &hw[port];
    h->uart->CR1 = 0U;
    h->uart->CR2 = 0U;
    h->uart->BRR = brr;
    h->tx->CCR = TX_IRQ; /* normal, byte, incrementing, IRQ on TC or TE */
    h->tx->CPAR = (uint32_t)(uintptr_t)&h->uart->DR;
    DMA1->IFCR = h->tx_tc >> 1;
    state[port] = (serial_state_t){0};
    h->uart->CR3 = USART_CR3_DMAT;
    h->uart->CR1 = USART_CR1_RE | USART_CR1_TE | USART_CR1_UE; /* 8N1 */
    Serial_reset_rx(port);
}

void MX_USART1_UART_Init(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_AFIO_REMAP_USART1_ENABLE();
    /* SWJ_CFG is write-only. Restore the board setting explicitly. */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
    pins(GPIOB, USART_IMU_TX_Pin, USART_IMU_RX_Pin);
    enable(SENSOR, BAUD_DIV(72000000U, 115200U));
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void MX_USART2_UART_Init(void)
{
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    pins(GPIOA, GPIO_PIN_2, GPIO_PIN_3);
    enable(LINK, BAUD_DIV(36000000U, 460800U));
    HAL_NVIC_SetPriority(USART2_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

static void rx_fault(serial_port_t port)
{
    hw[port].uart->CR3 &= ~(USART_CR3_DMAR | USART_CR3_EIE);
    state[port].fault = 1U;
    ++state[port].rx_errors;
}

void Serial_error_irq(serial_port_t port)
{
    USART_TypeDef *uart = hw[port].uart;
    if (uart->SR & UART_ERRORS)
    {
        (void)uart->DR;
        rx_fault(port);
    }
}

void Serial_rx_irq(serial_port_t port)
{
    const channel_t *h = &hw[port];
    if (DMA1->ISR & (h->rx_tc << 2))
    {
        DMA1->IFCR = h->rx_tc >> 1;
        rx_fault(port);
    }
}

/* A sticky TC flag disambiguates an exact lap. Read it on both sides
 * of CNDTR. Defer an in-progress reload rather than crediting it twice. */
int Serial_take(serial_port_t port, uint8_t *dst)
{
    const channel_t *h = &hw[port];
    serial_state_t *s = &state[port];
    const uint32_t modulo = h->size - 1U, start = s->cursor;
    uint32_t tc, end, n, advanced, i;
    uint32_t mask = Serial_lock();
    do {
        tc = DMA1->ISR & h->rx_tc;
        end = (0U - h->rx->CNDTR) & modulo;
    } while (tc != (DMA1->ISR & h->rx_tc));
    if (tc) DMA1->IFCR = tc | (tc << 1);
    if (s->fault || (h->uart->SR & UART_ERRORS) || (DMA1->ISR & (h->rx_tc << 2)))
        goto restart;
    if (!tc && end < start)
    {
        Serial_unlock(mask);
        return 0;
    }
    n = (end - start) & modulo;
    if (tc && end >= start) goto overrun;
    __DMB();
    for (i = 0U; i < n; ++i) dst[i] = h->data[(start + i) & modulo];
    __DMB();
    advanced = (0U - h->rx->CNDTR - end) & modulo;
    if (advanced + n >= h->size) goto overrun;
    if ((h->uart->SR & UART_ERRORS) || (DMA1->ISR & (h->rx_tc << 2)))
        goto restart;
    s->cursor = (uint16_t)end;
    Serial_unlock(mask);
    return (int)n;
overrun:
    ++s->overruns;
restart:
    Serial_reset_rx(port);
    Serial_unlock(mask);
    return -1;
}

/* Caller owns its slot until completion. TC here means the last byte
 * reached DR. The next normal transfer is paced by TXE, even if the
 * shift register still has bits on the wire. RX is never reconfigured. */
void Serial_tx_start(serial_port_t port, const uint8_t *data, uint16_t size)
{
    const channel_t *h = &hw[port];
    h->tx->CCR = TX_IRQ;
    DMA1->IFCR = h->tx_tc >> 1;
    h->tx->CMAR = (uint32_t)(uintptr_t)data;
    h->tx->CNDTR = size;
    state[port].tx_tick = HAL_GetTick();
    state[port].sending = 1U;
    __DMB();
    h->tx->CCR = TX_IRQ | DMA_CCR_EN;
}

static void tx_finish(serial_port_t port, uint8_t ok)
{
    const channel_t *h = &hw[port];
    h->tx->CCR = TX_IRQ;
    DMA1->IFCR = h->tx_tc >> 1;
    if (!state[port].sending) return;
    state[port].sending = 0U;
    if (!ok) ++state[port].tx_errors;
    if (port == SENSOR) IMU_tx_complete(ok);
    else Link_tx_complete(ok);
}

void Serial_tx_irq(serial_port_t port)
{
    uint32_t tc = hw[port].tx_tc, status = DMA1->ISR;
    if (status & (tc | (tc << 2))) tx_finish(port, (uint8_t)((status & (tc << 2)) == 0U));
}

void Serial_tx_watchdog(serial_port_t port, uint32_t now)
{
    uint32_t mask = Serial_lock();
    uint32_t age = now - state[port].tx_tick;
    if (state[port].sending && age >= 5U && age < 0x80000000U)
    {
        uint32_t tc = hw[port].tx_tc;
        tx_finish(port, (uint8_t)((DMA1->ISR & (tc | (tc << 2))) == tc));
    }
    Serial_unlock(mask);
}
