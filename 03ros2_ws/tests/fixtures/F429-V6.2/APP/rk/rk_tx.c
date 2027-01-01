#include "rk/rk_tx.h"
#include "rk/rk_link.h"
#include "chassis/chassis_control.h"
#include "arm/arm_control.h"
#include "servo/servo_bus.h"
#include "safety/safety_monitor.h"
#include "motor_bus/motor_bus_x42s.h"
#include "system/system_timing.h"
#include "system/system_tasks.h"
#include "system/uart_dma.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

typedef struct {
    cmd_ack_t payload;
    uint32_t created;
    uint16_t sequence;
    uint8_t tries,diag_pending;
    uint32_t due;
} ack_slot_t;
_Static_assert(sizeof(ack_slot_t)==20,"compact ACK");
typedef struct {
    tx_dma_t tx;
    ack_slot_t ack[16];
    uint16_t seq;
    uint8_t get,put,in_flight,diag_tries;
    uint32_t drops,prev_fail,report,diag;
} channel_t;
static channel_t ch[RK_PORTS];
static volatile uint8_t mirror;
SRAM_DMA uint8_t rk4_tx_dma[R1_WIRE],debug1_tx_dma[R1_WIRE];

void rk_tx_init(void)
{
    memset(ch,0,sizeof(ch));
    mirror=0;
    tx_open(&ch[0].tx,&huart4,rk4_tx_dma);
    tx_open(&ch[1].tx,&huart1,debug1_tx_dma);
    for(unsigned i=0;i<RK_PORTS;i++) {
        ch[i].report=HAL_GetTick()+20;
        ch[i].diag=HAL_GetTick()+250;
    }
}
void rk_tx_uart_error(void) { ch[0].tx.error=1; }
void rk_tx_debug_uart_error(void) { ch[1].tx.error=1; }
void rk_tx_uart_complete(void) { ch[0].tx.busy=0; }
void rk_tx_debug_uart_complete(void) { ch[1].tx.busy=0; }
void rk_tx_uart_aborted(unsigned port) { if(port<RK_PORTS) ch[port].tx.error=1; }
void rk_tx_subscribe(uint8_t enable) { mirror=enable; }
uint32_t rk_tx_drops(unsigned port) { return port<RK_PORTS?ch[port].drops:0; }

uint8_t rk_tx_ack(unsigned port,cmd_ack_t ack)
{
    if(port>=RK_PORTS) return 0;
    uint8_t queued=0;
    channel_t *c=ch+port;
    taskENTER_CRITICAL();
    if((uint8_t)(c->put-c->get)==16) ++c->drops;
    else {
        uint32_t now=HAL_GetTick();
        c->ack[c->put++&15]=(ack_slot_t){.payload=ack,.created=now,.due=now};
        queued=1;
    }
    taskEXIT_CRITICAL();
    return queued;
}

/* The caller holds the task lock from checking through queuing the ACK. */
uint8_t rk_tx_ack_space(void) { return (uint8_t)(ch[0].put-ch[0].get)<16; }

/* Called inside complete_ack's critical section after a successful push.
 * Bind the readback to this ACK, even on retry or back-to-back writes. */
void rk_tx_diag_updated(void)
{
    ch[0].ack[(ch[0].put-1U)&15U].diag_pending=1;
}

static void snapshot(robot_state_t *s,diag_t *d,uint32_t now)
{
    if(s) {
        *s=(robot_state_t){.tick_ms=now,.proto_schema=R1_SCHEMA};
        if(rk_online(now)) s->sys_flags|=R1_LINK;
        safety_snapshot(s);
    }
    if(d) {
        *d=(diag_t){.uptime_ms=now,.fw_build_id=0x00060002U};
        motor_bus_x42s_stats_t st;
        motor_bus_x42s_get_stats(&st);
        d->bus3_peak_us=sat16(motor_bus_peak_us());
        d->bus3_tx_fails=sat16(st.tx_failed);
        d->free_heap_bytes=(uint32_t)xPortGetFreeHeapSize();
        system_tasks_read_stack_space(d->task_stacks);
        d->rk_rx_bad_crc=rk_bad_crc();
        d->rk_tx_drops_uart4=rk_tx_drops(0);
    }
    chassis_snapshot(s,d);
    arm_snapshot(s,d);
    servo_snapshot(s,d);
}

static uint8_t wire(channel_t *c,uint8_t type,uint16_t seq,const void *data,uint16_t n,uint32_t now)
{
    uint8_t buf[R1_WIRE];
    uint16_t len=r1_encode(buf,type,seq,data,n);
    return tx_send(&c->tx,buf,len,now);
}

static void service(channel_t *c,uint8_t telemetry,uint32_t now)
{
    if(!tx_ready(&c->tx,now)) return;
    uint8_t lost=c->tx.fail!=c->prev_fail;
    uint8_t updated=0;
    c->prev_fail=c->tx.fail;
    /* The consumer retains its ACK until DMA releases the source. One
     * bounded retry. Producer overflow always belongs to this port. */
    taskENTER_CRITICAL();
    if(c->in_flight) {
        ack_slot_t *a=&c->ack[c->get&15];
        updated=!lost && a->diag_pending;
        if(!lost || a->tries>=2) { ++c->get; c->drops+=lost; }
        else a->due=now+1;
        c->in_flight=0;
    } else if(c->diag_tries) {
        /* One retry for a failed immediate readback, just like its ACK. */
        updated=lost && c->diag_tries<2;
        if(!updated) { c->drops+=lost; c->diag_tries=0; }
    } else c->drops+=lost;
    while(c->get!=c->put && now-c->ack[c->get&15].created>600U &&
          (int32_t)(now-c->ack[c->get&15].created)>0) { ++c->get; ++c->drops; }
    ack_slot_t *a=c->get!=c->put ? &c->ack[c->get&15]:NULL;
    taskEXIT_CRITICAL();
    if(updated) {
        diag_t d;
        ++c->diag_tries;
        snapshot(NULL,&d,now);
        (void)wire(c,DIAG_SNAPSHOT,++c->seq,&d,sizeof(d),now);
        return; /* Keep the independent 500 ms deadline. */
    }
    if(a) {
        if((int32_t)(now-a->due)<0) return;
        if(!a->tries++) a->sequence=++c->seq;
        c->in_flight=1;
        (void)wire(c,CMD_ACK,a->sequence,&a->payload,sizeof(a->payload),now);
        return;
    }
    if(!telemetry) return;
    if((int32_t)(now-c->report)>=0) {
        robot_state_t s;
        snapshot(&s,NULL,now);
        (void)wire(c,ROBOT_STATE,++c->seq,&s,sizeof(s),now);
        c->report+=20U*(1U+(now-c->report)/20U);
    } else if((int32_t)(now-c->diag)>=0) {
        diag_t d;
        snapshot(NULL,&d,now);
        (void)wire(c,DIAG_SNAPSHOT,++c->seq,&d,sizeof(d),now);
        c->diag+=500U*(1U+(now-c->diag)/500U);
    }
}
void rk_tx_poll(uint32_t now)
{
    service(ch,1,now);
    service(ch+1,mirror,now);
}
void rk_tx_task(void *argument)
{
    (void)argument;
    uint32_t next=osKernelGetTickCount();
    for(;;) {
        safety_beat(SAFETY_BEAT_RKTX);
        rk_tx_poll(HAL_GetTick());
        system_wait_period(&next,1);
    }
}
