#ifndef RK_TX_H
#define RK_TX_H
#include "rk/rk_protocol.h"
void rk_tx_init(void);
void rk_tx_uart_error(void);
void rk_tx_debug_uart_error(void);
void rk_tx_uart_complete(void);
void rk_tx_debug_uart_complete(void);
void rk_tx_uart_aborted(unsigned port);
uint8_t rk_tx_ack(unsigned port,cmd_ack_t a);
uint8_t rk_tx_ack_space(void);
void rk_tx_diag_updated(void);
void rk_tx_subscribe(uint8_t enable);
uint32_t rk_tx_drops(unsigned port);
void rk_tx_poll(uint32_t now);
void rk_tx_task(void *argument);
#endif
