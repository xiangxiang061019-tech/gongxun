#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "system/uart_dma.h"
#include "system/fault_capture.h"
#include "rk/rk_link.h"
#include "rk/rk_tx.h"
#include "servo/servo_bus.h"
#include "ops/ops_link.h"
#include "motor_bus/motor_bus_x42s.h"
#include "cmsis_os.h"
#include "task.h"

int critical_depth;
static uint32_t now,mask;
test_gpio_t test_gpio_a;
struct test_core_debug test_core_debug;
struct test_dwt test_dwt;
uint32_t SystemCoreClock=180000000;
static test_uart_regs_t regs[7];
static DMA_HandleTypeDef streams[7];
#define UART(i) UART_HandleTypeDef huart##i={&regs[i],&streams[i],{460800}}
UART(1); UART(2); UART(3); UART(4); UART(6);
typedef struct {
    uint8_t *dma,wire[128],refuse;
    uint16_t end,cap,n;
    unsigned starts,types[256];
} link_io_t;
static link_io_t io[7];
static unsigned delay_uart4,uart4_due;
uint32_t HAL_GetTick(void) { return now; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask=1; }
void __enable_irq(void) { mask=0; }
void __set_PRIMASK(uint32_t value) { mask=value; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u,uint8_t *buf,uint16_t n)
{
    link_io_t *c=io+(u->Instance-regs);
    c->dma=buf; c->cap=n; c->end=0; u->hdmarx->remaining=n;
    return HAL_OK;
}
static void idle(unsigned id)
{
    uint16_t n=io[id].end;
    if(id==4) rk_link_uart_rx_event(n);
    if(id==1) rk_link_debug_uart_rx_event(n);
    if(id==2) ops_link_rx_event(n);
    if(id==3) motor_bus_x42s_rx_event();
    if(id==6) servo_rx_chunk(n);
}
static void inject(unsigned id,const uint8_t *bytes,unsigned n)
{
    link_io_t *c=io+id;
    assert(c->dma && c->cap);
    for(unsigned i=0;i<n;i++) {
        c->dma[c->end++]=bytes[i];
        if(c->end==c->cap) c->end=0;
        streams[id].remaining=c->cap-c->end;
        if(!c->end || c->end==c->cap/2) idle(id);
    }
    idle(id);
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *u,const uint8_t *p,uint16_t n)
{
    unsigned id=(unsigned)(u->Instance-regs);
    link_io_t *c=io+id;
    assert(n>=3 && n<=sizeof(c->wire) && !(mask && id==2 && !c->dma));
    if(c->refuse) return HAL_BUSY;
    memcpy(c->wire,p,n); c->n=n; ++c->starts;
    if(id==4 || id==1 || id==2) {
        assert(n>=10 && p[0]==0xa5 && p[1]==0x5a && p[2]==2 && n==10+p[6] && !p[7]);
        assert(r1_crc(0xffff,p+2,n-4)==p[n-2]+256*p[n-1]);
        ++c->types[p[3]];
    }
    if(id==4 && delay_uart4) {
        assert(!uart4_due);
        uart4_due=now+(10000U*n+460799U)/460800U;
    } else if(id==4) rk_tx_uart_complete();
    if(id==1) rk_tx_debug_uart_complete();
    if(id==2) ops_link_tx_complete();
#ifndef TEST_TIMED_MOTOR
    if(id==3) motor_bus_x42s_uart_tx_complete();
#endif
    if(id==6) servo_tx_complete();
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef *u)
{
    if(u==&huart3) motor_bus_x42s_uart_tx_aborted();
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef *u)
{
    if(u==&huart1) rk_link_rx_aborted(1);
    if(u==&huart4) rk_link_rx_aborted(0);
    if(u==&huart2) ops_link_rx_aborted();
    if(u==&huart3) motor_bus_x42s_uart_rx_aborted();
    if(u==&huart6) servo_rx_aborted();
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) { (void)u; return HAL_OK; }
void fault_capture(uint32_t id) { fprintf(stderr,"unexpected panic %u\n",id); abort(); }
void Error_Handler(void) { abort(); }
osMessageQueueId_t osMessageQueueNew(uint32_t count,uint32_t n,const void *attr)
{ (void)count; (void)n; (void)attr; return (void*)1; }
uint32_t osMessageQueueGetSpace(osMessageQueueId_t q) { (void)q; return 32; }
uint32_t osMessageQueueGetCount(osMessageQueueId_t q) { (void)q; return 0; }
int osMessageQueueReset(osMessageQueueId_t q) { (void)q; return 0; }
int osMessageQueueGet(osMessageQueueId_t q,void *p,uint8_t *prio,uint32_t wait)
{ (void)q;(void)p;(void)prio;(void)wait; return osError; }
int osMessageQueuePut(osMessageQueueId_t q,const void *p,uint8_t prio,uint32_t wait)
{ (void)q;(void)p;(void)prio;(void)wait; return osOK; }
#endif
