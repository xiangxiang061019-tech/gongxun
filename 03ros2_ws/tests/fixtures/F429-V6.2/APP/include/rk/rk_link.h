#ifndef RK_LINK_H
#define RK_LINK_H
#include "rk/rk_protocol.h"
enum { RK_LINK_SOURCE_PRIMARY, RK_LINK_SOURCE_DEBUG, RK_PORTS };
void rk_link_init(void);
void rk_link_uart_error(void);
void rk_link_debug_uart_error(void);
void rk_link_rx_aborted(unsigned port);
void rk_link_uart_rx_event(uint16_t end);
void rk_link_debug_uart_rx_event(uint16_t end);
void rk_rx_task(void *argument);
void rk_rx_poll(void);
void complete_ack(unsigned port,uint16_t seq,uint8_t type,uint8_t code,int32_t detail);
void rk_receive(unsigned port,uint8_t type,uint16_t seq,const uint8_t *p,uint16_t n,uint32_t ms,uint8_t good);
uint32_t rk_bad_crc(void);
uint8_t rk_online(uint32_t now);
#endif
