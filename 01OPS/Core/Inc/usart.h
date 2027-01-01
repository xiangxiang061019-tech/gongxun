#ifndef OPS_USART_H
#define OPS_USART_H
#include "main.h"

typedef enum { SENSOR = 0, LINK = 1 } serial_port_t;
void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void Serial_reset_rx(serial_port_t port);
/* dst has the full ring capacity. Negative return invalidates any partial frame. */
int Serial_take(serial_port_t port, uint8_t *dst);
void Serial_tx_start(serial_port_t port, const uint8_t *data, uint16_t size);
void Serial_tx_watchdog(serial_port_t port, uint32_t now);
void Serial_error_irq(serial_port_t port);
void Serial_rx_irq(serial_port_t port);
void Serial_tx_irq(serial_port_t port);

/* Preserve an outer, potentially stricter BASEPRI. EXTI and tick stay live. */
static inline uint32_t Serial_lock(void)
{
    uint32_t old = __get_BASEPRI();
    __set_BASEPRI_MAX(2U << (8U - __NVIC_PRIO_BITS));
    __DSB();
    __ISB();
    return old;
}
static inline void Serial_unlock(uint32_t old)
{
    __DMB();
    __set_BASEPRI(old);
}
#endif
