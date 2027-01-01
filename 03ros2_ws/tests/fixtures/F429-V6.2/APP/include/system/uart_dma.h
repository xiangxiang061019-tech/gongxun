#ifndef UART_DMA_H
#define UART_DMA_H
#include "system/uart_abort.h"
#include "system/uart_recover.h"
#include <stdint.h>

#define SRAM_DMA __attribute__((section(".sram1_dma"),aligned(4)))
#define RX_BYTES 256U /* >5 ms of continuous 8N1 at 460800 */
typedef struct { uint32_t ms; uint16_t end,loss; } rx_mark_t;
typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t *dma;
    uint16_t capacity,last;
    volatile uint16_t put,get,head,tail;
    volatile uint16_t loss;
    uint16_t seen;
    rx_mark_t mark[16];
    uint8_t data[RX_BYTES];
    volatile uint8_t restart,armed;
    uart_abort_t abort;
    uint32_t retry;
} rx_dma_t;
_Static_assert(sizeof(((rx_dma_t*)0)->mark)==128,"16 DMA events");
typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t *dma;
    volatile uint8_t busy,error;
    uint32_t deadline,fail;
    uart_recovery_t recovery;
} tx_dma_t;
void rx_open(rx_dma_t *rx,UART_HandleTypeDef *u,uint8_t *dma,uint16_t n);
void rx_event(rx_dma_t *rx,uint16_t end);
void rx_service(rx_dma_t *rx,uint32_t now);
int rx_pop(rx_dma_t *rx,uint8_t *b,uint32_t *ms); /* -1 = discontinuity */
void tx_open(tx_dma_t *tx,UART_HandleTypeDef *u,uint8_t *dma);
uint8_t tx_ready(tx_dma_t *tx,uint32_t now);
uint8_t tx_send(tx_dma_t *tx,const uint8_t *p,uint16_t n,uint32_t now);
#endif
