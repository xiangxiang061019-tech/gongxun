#ifndef SYSTEM_UART_RECOVER_H
#define SYSTEM_UART_RECOVER_H
#include "usart.h"

/* The HAL UART DMA callback reports both directions through ErrorCode.
 * Only a non-zero TX stream error belongs to the transmitter. */
static inline uint8_t uart_dma_tx_error(uint32_t is_dma, uint32_t tx_stream_error)
{
    return (uint8_t)(is_dma && tx_stream_error);
}

typedef struct { uint32_t retry_ms; uint8_t attempts; } uart_recovery_t;

/* Fail closed on an ambiguous DMA owner. Three short probes, then 100 ms
 * backoff. Touch only this UART's TX stream. Never recycle a live buffer. */
static inline uint8_t uart_recover_tx(UART_HandleTypeDef *u, uart_recovery_t *state, uint32_t now)
{
    if (state->attempts && (int32_t)(now-state->retry_ms)<0) return 0;
    if (state->attempts<4U) ++state->attempts;
    state->retry_ms=now+(state->attempts<4U ? 5U : 100U);
#if defined(DMA_SxCR_EN)
    DMA_HandleTypeDef *d=u->hdmatx;
    if (!d) return 0;
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    ATOMIC_CLEAR_BIT(u->Instance->CR1,USART_CR1_TXEIE | USART_CR1_TCIE);
    ATOMIC_CLEAR_BIT(u->Instance->CR3,USART_CR3_DMAT);
    /* F4 HAL selects FCR only for an exact DMA_IT_FE argument. Mask TC
     * before clearing EN, including streams whose EN already fell on error. */
    __HAL_DMA_DISABLE_IT(d,DMA_IT_TC | DMA_IT_HT | DMA_IT_TE | DMA_IT_DME);
    __HAL_DMA_DISABLE_IT(d,DMA_IT_FE);
    __DSB();
    __set_PRIMASK(mask);
    /* Let HAL wait with the tick running and release BUSY and its lock.
     * Abort on a non-BUSY stream would return HAL_DMA_ERROR_NO_XFER. */
    if (d->State==HAL_DMA_STATE_BUSY) {
        if (HAL_DMA_Abort(d)!=HAL_OK) return 0;
    } else if (d->Instance->CR & DMA_SxCR_EN) {
        __HAL_DMA_DISABLE(d);
    }
    __DSB();
    if ((d->Instance->CR & DMA_SxCR_EN)!=0U) return 0;
    if (d->State!=HAL_DMA_STATE_READY || d->ErrorCode!=HAL_DMA_ERROR_NONE) {
        if (HAL_DMA_DeInit(d)!=HAL_OK || HAL_DMA_Init(d)!=HAL_OK) return 0;
    }
    if (HAL_UART_AbortTransmit(u)!=HAL_OK || u->gState!=HAL_UART_STATE_READY ||
        d->State!=HAL_DMA_STATE_READY || (d->Instance->CR & DMA_SxCR_EN)) return 0;
#else
    if (HAL_UART_AbortTransmit_IT(u)!=HAL_OK) return 0;
#endif
    state->attempts=0;
    return 1;
}
#endif
