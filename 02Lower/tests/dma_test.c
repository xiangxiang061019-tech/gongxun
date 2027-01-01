/* Compile the F4 register path of the production inline, including the
 * HAL's exact-equality FCR selector. A disable with TCIE armed raises TC. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define TEST_MAIN_H
#define DMA_SxCR_EN 1U
#define DMA_IT_TC 16U
#define DMA_IT_HT 8U
#define DMA_IT_TE 4U
#define DMA_IT_DME 2U
#define DMA_IT_FE 128U
#define ALL_CR (DMA_IT_TC|DMA_IT_HT|DMA_IT_TE|DMA_IT_DME)
#define USART_CR1_TXEIE 128U
#define USART_CR1_TCIE 64U
#define USART_CR3_DMAT 128U
#define HAL_DMA_STATE_BUSY 2U
#define HAL_DMA_STATE_READY 1U
#define HAL_DMA_ERROR_NONE 0U
#define HAL_UART_STATE_READY 32U
enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
typedef struct { uint32_t CR,FCR; } stream_t;
typedef struct { uint32_t CR1,CR3; } port_t;
typedef struct { stream_t *Instance; uint32_t State,ErrorCode; } DMA_HandleTypeDef;
typedef struct { port_t *Instance; DMA_HandleTypeDef *hdmatx; uint32_t gState; } UART_HandleTypeDef;
static unsigned masked,aborts,uart_aborts,disables,completions,flags,stuck,inits,fail_uart;
static port_t regs;
#define __DSB() ((void)0)
#define __get_PRIMASK() masked
#define __disable_irq() (masked=1)
#define __set_PRIMASK(x) (masked=(x))
#define ATOMIC_CLEAR_BIT(reg,bits) ((reg)&=~(bits))
#define __HAL_DMA_DISABLE_IT(d,b) (((b)!=DMA_IT_FE)?((d)->Instance->CR&=~(b)):((d)->Instance->FCR&=~(b)))
static void disable_stream(DMA_HandleTypeDef *d)
{
    ++disables;
    if((d->Instance->CR&DMA_SxCR_EN) && (d->Instance->CR&DMA_IT_TC)) ++completions;
    if(!stuck) d->Instance->CR&=~DMA_SxCR_EN;
}
#define __HAL_DMA_DISABLE(d) disable_stream(d)
static int HAL_DMA_Abort(DMA_HandleTypeDef *d)
{
    ++aborts;
    assert(!masked && !(regs.CR1&192U) && !(regs.CR3&128U));
    assert(!(d->Instance->CR&ALL_CR) && !(d->Instance->FCR&DMA_IT_FE));
    if(d->State!=HAL_DMA_STATE_BUSY) return HAL_ERROR;
    disable_stream(d);
    if(d->Instance->CR&DMA_SxCR_EN) { d->State=3; return HAL_TIMEOUT; }
    d->State=HAL_DMA_STATE_READY;
    flags=0;
    return HAL_OK;
}
static int HAL_DMA_DeInit(DMA_HandleTypeDef *d)
{
    if(d->State==HAL_DMA_STATE_BUSY) return HAL_BUSY;
    assert(!(d->Instance->CR&DMA_SxCR_EN));
    flags=d->State=0;
    return HAL_OK;
}
static int HAL_DMA_Init(DMA_HandleTypeDef *d)
{
    ++inits; d->State=HAL_DMA_STATE_READY; d->ErrorCode=HAL_DMA_ERROR_NONE;
    return HAL_OK;
}
static int HAL_UART_AbortTransmit(UART_HandleTypeDef *u)
{
    ++uart_aborts;
    assert(!flags && !(u->hdmatx->Instance->CR&DMA_SxCR_EN));
    if(!fail_uart) u->gState=HAL_UART_STATE_READY;
    return HAL_OK;
}
#include "system/uart_recover.h"
int main(void)
{
    /* Direction bit 7 of CR must not be modified by a combined FE mask. */
    for(unsigned en=0;en<=1;en++) {
        stream_t stream={ALL_CR|en|128U,DMA_IT_FE|5U};
        DMA_HandleTypeDef d={&stream,HAL_DMA_STATE_BUSY,en?0:6};
        UART_HandleTypeDef u={&regs,&d,33};
        regs=(port_t){192U|4U,128U|64U}; flags=63;
        uart_recovery_t r={0};
        assert(uart_recover_tx(&u,&r,1) && !r.attempts);
        assert(aborts==en+1 && uart_aborts==en+1 && disables==en+1 && !completions);
        assert(stream.CR==128 && stream.FCR==5 && regs.CR1==4 && regs.CR3==64);
        assert(d.State==HAL_DMA_STATE_READY && u.gState==HAL_UART_STATE_READY && !flags && !masked);
        printf("PASS TX DMA BUSY EN=%u TCIE=1 FEIE=1 probes=1 READY TxCplt=%u\n",en,completions);
    }
    assert(inits==1);
    stream_t stream={ALL_CR|1,DMA_IT_FE};
    DMA_HandleTypeDef d={&stream,HAL_DMA_STATE_BUSY,6};
    UART_HandleTypeDef u={&regs,&d,33};
    uart_recovery_t r={0};
    stuck=1;
    assert(!uart_recover_tx(&u,&r,UINT32_MAX-1U));
    assert(!uart_recover_tx(&u,&r,2) && r.attempts==1);
    assert(!uart_recover_tx(&u,&r,3) && r.attempts==2 && uart_aborts==2 && inits==1);
    stuck=0; fail_uart=1;
    assert(!uart_recover_tx(&u,&r,8) && r.attempts==3);
    fail_uart=0;
    assert(uart_recover_tx(&u,&r,13) && !r.attempts && !completions && inits==2);
    puts("PASS stuck EN no reuse, rollover, non-READY UART held, retry recovery");
    return 0;
}
