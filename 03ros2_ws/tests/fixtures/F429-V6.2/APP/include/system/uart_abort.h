#ifndef SYSTEM_UART_ABORT_H
#define SYSTEM_UART_ABORT_H

#include "usart.h"

typedef struct {
    volatile uint8_t completed;
    uint8_t pending;
    uint32_t deadline;
} uart_abort_t;

/* HAL can call the completion handler during the start call. Keep DMA buffer
 * ownership until completion, even when the deadline has passed. */
static inline HAL_StatusTypeDef uart_abort_step(
    uart_abort_t *abort, UART_HandleTypeDef *uart,
    HAL_StatusTypeDef (*start)(UART_HandleTypeDef *), uint32_t now,
    uint32_t timeout)
{
    if (!abort->pending) {
        abort->completed = 0U;
        abort->pending = 1U;
        abort->deadline = now + timeout;
        if (start(uart) != HAL_OK) {
            abort->pending = 0U;
            return HAL_ERROR;
        }
    }
    if (abort->completed) {
        abort->pending = 0U;
        return HAL_OK;
    }
    return (int32_t)(now - abort->deadline) >= 0 ? HAL_TIMEOUT : HAL_BUSY;
}

#endif
