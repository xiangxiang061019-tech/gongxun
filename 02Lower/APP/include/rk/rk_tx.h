#ifndef RK_TX_H
#define RK_TX_H
#include <stdint.h>
#include "rk/rk_link.h"
uint8_t rk_tx_init(void);
void rk_tx_report_startup_failure(void);
uint8_t rk_tx_startup_failure_pending(void);
void rk_tx_uart_aborted(uint8_t source);
void rk_tx_uart_complete(void);
void rk_tx_uart_error(void);
void rk_tx_debug_uart_complete(void);
void rk_tx_debug_uart_error(void);
void rk_tx_task(void *argument);
void rk_link_send_status(const rk_chassis_status_t *status);
void rk_link_send_ops_text(const char *line, uint8_t length);
void rk_tx_nav_ack(uint16_t sequence, uint8_t type, uint8_t code);
void rk_tx_nav_ack_from(uint8_t source, uint16_t sequence,
                        uint8_t type, uint8_t code);
uint32_t rk_tx_error_count(void);
#endif
