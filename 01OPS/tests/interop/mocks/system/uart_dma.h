/* Replace only the peer's UART driver and RTOS in the host build. */
#ifndef PEER_MOCK_DMA_H
#define PEER_MOCK_DMA_H
#include <stdint.h>
#define SRAM_DMA
#define RX_BYTES 256U
typedef struct { uint16_t loss; uint8_t restart; struct { uint8_t completed; } abort; } rx_dma_t;
typedef struct { uint8_t busy, error; } tx_dma_t;
extern int huart2;
uint32_t HAL_GetTick(void);
void rx_open(rx_dma_t *, int *, uint8_t *, uint16_t);
void rx_event(rx_dma_t *, uint16_t);
void rx_service(rx_dma_t *, uint32_t);
int rx_pop(rx_dma_t *, uint8_t *, uint32_t *);
void tx_open(tx_dma_t *, int *, uint8_t *);
uint8_t tx_ready(tx_dma_t *, uint32_t);
uint8_t tx_send(tx_dma_t *, const uint8_t *, uint16_t, uint32_t);
#endif
