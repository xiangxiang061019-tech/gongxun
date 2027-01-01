#include "system/uart_dma.h"
#include <string.h>

static void start_rx(rx_dma_t *r)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    r->head=r->tail=0;
    r->put=r->get=r->last=0;
    r->armed=HAL_UARTEx_ReceiveToIdle_DMA(r->uart,r->dma,r->capacity)==HAL_OK;
    r->restart=!r->armed;
    __set_PRIMASK(irq);
}

void rx_open(rx_dma_t *r,UART_HandleTypeDef *u,uint8_t *dma,uint16_t n)
{
    memset(r,0,sizeof(*r));
    r->uart=u; r->dma=dma; r->capacity=n;
    start_rx(r);
}

/* Same preemption priority for HT/TC and IDLE. Publish the event only after
 * the complete span was copied. An overflow never splices two frames. */
void rx_event(rx_dma_t *r,uint16_t end)
{
    if(!r->armed || r->restart || end>r->capacity) return;
#ifdef __HAL_DMA_GET_COUNTER
    end=(uint16_t)(r->capacity-__HAL_DMA_GET_COUNTER(r->uart->hdmarx));
#endif
    if(end==r->capacity) end=0;
    uint16_t off=r->last,n=(uint16_t)((end+r->capacity-off)%r->capacity);
    if(!n) return;
    r->last=end;
    uint16_t pos=r->put,h=r->head;
    if((uint16_t)(h-r->tail)>=16 || (uint16_t)(pos-r->get)+n>RX_BYTES) {
        ++r->loss;
        return;
    }
    for(unsigned i=0;i<n;i++) {
        r->data[pos++&(RX_BYTES-1)]=r->dma[off++];
        if(off==r->capacity) off=0;
    }
    r->mark[h&15]=(rx_mark_t){HAL_GetTick(),pos,r->loss};
    r->put=pos;
    __DMB();
    r->head=(uint16_t)(h+1);
}

int rx_pop(rx_dma_t *r,uint8_t *b,uint32_t *ms)
{
    uint16_t t=r->tail;
    if(t==r->head || r->restart) return 0;
    __DMB();
    rx_mark_t m=r->mark[t&15];
    if(m.loss!=r->seen) { r->seen=m.loss; return -1; }
    uint16_t g=r->get;
    *b=r->data[g&(RX_BYTES-1)];
    *ms=m.ms;
    __DMB();
    r->get=(uint16_t)(g+1);
    if(r->get==m.end) r->tail=(uint16_t)(t+1);
    return 1;
}

void rx_service(rx_dma_t *r,uint32_t now)
{
    if(!r->restart || (r->retry && (int32_t)(now-r->retry)<0)) return;
    r->armed=0;
    HAL_StatusTypeDef result=uart_abort_step(&r->abort,r->uart,HAL_UART_AbortReceive_IT,now,8);
    if(result==HAL_BUSY) return;
    if(result!=HAL_OK && HAL_UART_AbortReceive(r->uart)!=HAL_OK) {
        r->retry=now+10;
        return;
    }
    r->abort=(uart_abort_t){0};
    ++r->loss;
    r->retry=0;
    start_rx(r);
}

void tx_open(tx_dma_t *t,UART_HandleTypeDef *u,uint8_t *dma)
{
    memset(t,0,sizeof(*t));
    t->uart=u; t->dma=dma;
}

uint8_t tx_ready(tx_dma_t *t,uint32_t now)
{
    if(t->error || (t->busy && (int32_t)(now-t->deadline)>=0)) {
        t->error=1;
        if(!uart_recover_tx(t->uart,&t->recovery,now)) return 0;
        ++t->fail;
        t->busy=t->error=0;
    }
    return !t->busy;
}

uint8_t tx_send(tx_dma_t *t,const uint8_t *p,uint16_t n,uint32_t now)
{
    if(!tx_ready(t,now)) return 0;
    memcpy(t->dma,p,n);
    t->deadline=now+8;
    t->busy=1;
    __DMB();
    if(HAL_UART_Transmit_DMA(t->uart,t->dma,n)==HAL_OK) return 1;
    t->error=1;
    return 0;
}
