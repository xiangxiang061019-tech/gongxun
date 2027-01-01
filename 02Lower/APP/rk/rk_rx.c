#include "rk/rk_link.h"
#include "rk/rk_tx.h"
#include "chassis/chassis_control.h"
#include "arm/arm_control.h"
#include "servo/servo_bus.h"
#include "ops/ops_link.h"
#include "safety/safety_monitor.h"
#include "system/uart_dma.h"
#include "system/system_timing.h"
#include "config/config_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define WINDOW_MS 600U
typedef struct {
    uint32_t stamp;
    cmd_ack_t ack;
    uint8_t len,valid,payload[sizeof(traj_seg_t)];
} transaction_t;
typedef struct {
    rx_dma_t dma;
    parser_t parser;
    transaction_t commands[32];
    uint16_t seq;
    uint8_t valid,next;
    uint32_t last;
} port_t;
static port_t ports[RK_PORTS];
static volatile unsigned owner;
enum { GRIP_SET_BOUNDS=3 };
SRAM_DMA uint8_t rk4_rx_dma[256],debug1_rx_dma[256];

void rk_link_init(void)
{
    memset(ports,0,sizeof(ports));
    owner=0;
    rx_open(&ports[0].dma,&huart4,rk4_rx_dma,sizeof(rk4_rx_dma));
    rx_open(&ports[1].dma,&huart1,debug1_rx_dma,sizeof(debug1_rx_dma));
}
void rk_link_uart_rx_event(uint16_t end) { rx_event(&ports[0].dma,end); }
void rk_link_debug_uart_rx_event(uint16_t end) { rx_event(&ports[1].dma,end); }
void rk_link_uart_error(void) { ports[0].dma.restart=1; }
void rk_link_debug_uart_error(void) { ports[1].dma.restart=1; }
void rk_link_rx_aborted(unsigned port) { if(port<RK_PORTS) ports[port].dma.abort.completed=1; }
uint32_t rk_bad_crc(void) { return ports[0].parser.bad_crc+ports[1].parser.bad_crc; }
uint8_t rk_online(uint32_t now)
{
    taskENTER_CRITICAL();
    const port_t *p=ports+owner;
    /* A higher priority RX task may have published a newer stamp since
     * SafetyTask sampled its clock. Never subtract that from an older tick. */
    if((int32_t)(now-p->last)<0) now=HAL_GetTick();
    uint8_t live=p->valid && now-p->last<=RK_LINK_TIMEOUT_MS;
    taskEXIT_CRITICAL();
    return live;
}

/* RkRxTask is the only producer. OpsTask and ChassisTask may complete
 * an ACK at any boundary. The whole lookup/admit/publish step is atomic.
 * A pending command stays pinned even during long IMU calibration. */
static uint8_t accept_sequence(port_t *p,uint16_t seq,uint32_t ms)
{
    if(p->valid && ms-p->last<WINDOW_MS && (int16_t)(seq-p->seq)<=0) return 0;
    p->seq=seq;
    p->last=ms;
    p->valid=1;
    return 1;
}

static uint8_t transaction_new(port_t *p,cmd_ack_t *a,const uint8_t *data,uint16_t n,
                               uint32_t stamp,uint8_t stream)
{
    if(!stream) {
        for(unsigned i=0;i<32;i++) {
            transaction_t *t=p->commands+i;
            if(!t->valid || t->ack.req_seq!=a->req_seq ||
               /* DMA may have timestamped the duplicate before OpsTask
                * published the original ACK. Age from the current tick. */
               (t->ack.code!=ACK_PENDING && HAL_GetTick()-t->stamp>=WINDOW_MS)) continue;
            if(t->ack.req_type!=a->req_type || t->len!=n || memcmp(data,t->payload,n))
                a->code=CONFLICT;
            else *a=t->ack;
            return 0;
        }
    }
    if(!accept_sequence(p,a->req_seq,stamp)) { a->code=CONFLICT; return 0; }
    if(stream) return 1;
    for(unsigned k=0;k<32;k++) {
        transaction_t *t=p->commands+(p->next++&31);
        if(t->valid && t->ack.code==ACK_PENDING) continue;
        t->stamp=stamp;
        t->ack=*a;
        t->len=(uint8_t)n;
        memcpy(t->payload,data,n);
        t->valid=1;
        return 1;
    }
    a->code=QUEUE_FULL;
    return 0;
}

static uint8_t diag_write(uint8_t type,const uint8_t *p,uint16_t n)
{
    return (type==ARM_CMD && n==sizeof(arm_cmd_t) && p[0]==ARM_CONFIG) ||
           (type==SERVO_CMD && n==sizeof(servo_cmd_t) && p[0]==GRIP_SET_BOUNDS);
}

void complete_ack(unsigned port,uint16_t seq,uint8_t type,uint8_t code,int32_t detail)
{
    if(port>=RK_PORTS || code==ACK_PENDING) return;
    taskENTER_CRITICAL();
    for(unsigned i=0;i<32;i++) {
        transaction_t *t=ports[port].commands+i;
        if(t->valid && t->ack.req_seq==seq && t->ack.req_type==type && t->ack.code==ACK_PENDING) {
            t->ack.code=code;
            t->ack.detail=detail;
            t->stamp=HAL_GetTick();
            if(rk_tx_ack(port,t->ack) && !port && code==ACK_OK && diag_write(type,t->payload,t->len))
                rk_tx_diag_updated();
            break;
        }
    }
    taskEXIT_CRITICAL();
}

static uint8_t system_command(const sys_cmd_t *c,uint32_t ms)
{
    switch(c->cmd) {
    case 1: safety_request_estop(0); return ACK_OK;
    case 2: return c->magic==0xa55a?safety_service_reset():BAD_PARAM;
    case 3: return chassis_debug(c,ms);
    case 4:
        if(c->arg>1 || c->val0<0 || c->val0>1) return BAD_PARAM;
        rk_tx_subscribe(c->arg || c->val0);
        return ACK_OK;
    case 5: return chassis_rls_reset();
    default: return BAD_PARAM;
    }
}

static uint8_t dispatch(unsigned port,uint8_t type,uint16_t seq,const uint8_t *p,uint16_t n,uint32_t ms)
{
#define UNPACK(T) T c; if(n!=sizeof(c)) return BAD_PARAM; memcpy(&c,p,n)
    switch(type) {
    case CHASSIS_MANUAL: { UNPACK(manual_t); return chassis_manual(&c,ms); }
    case TRAJ_UPLOAD: return chassis_upload(p,n,port);
    case TRAJ_CTRL: { UNPACK(traj_ctrl_t); return chassis_action(&c,port,ms); }
    case ARM_CMD: { UNPACK(arm_cmd_t); return arm_dispatch(&c); }
    case SERVO_CMD: {
        UNPACK(servo_cmd_t);
        if(c.cmd==4U && c.id==SERVO_TRAY_ID && !arm_wire_tray_permitted()) return BUSY;
        return servo_dispatch(&c);
    }
    case OPS_CTRL: {
        UNPACK(ops_cmd_t);
        taskENTER_CRITICAL();
        uint8_t rc=ops_request(&c,port,seq,chassis_ops_stationary(c.cmd));
        taskEXIT_CRITICAL();
        return rc;
    }
    case SYS_CTRL: { UNPACK(sys_cmd_t); return system_command(&c,ms); }
    default: return BAD_PARAM;
    }
#undef UNPACK
}

void rk_receive(unsigned port,uint8_t type,uint16_t seq,const uint8_t *p,uint16_t n,uint32_t ms,uint8_t good)
{
    if(port>=RK_PORTS || type>=CMD_ACK) return;
    uint8_t stream=type==CHASSIS_MANUAL || (type==TRAJ_CTRL && n==sizeof(traj_ctrl_t) && p[0]==2);
    cmd_ack_t a={seq,type,ACK_PENDING,0};
    if(!good || !n || n>sizeof(traj_seg_t)) {
        a.code=good?BAD_PARAM:CRC_FAIL;
        if(!stream) rk_tx_ack(port,a);
        return;
    }
    /* ARM_STOP is the explicit out-of-order override. A repeated SYS_CTRL
     * ESTOP must return the cached result after a valid SERVICE_RESET. */
    if(type==ARM_CMD && n==sizeof(arm_cmd_t) && p[0]==ARM_STOP) {
        a.code=dispatch(port,type,seq,p,n,ms);
        rk_tx_ack(port,a);
        return;
    }
    if(type==CHASSIS_MANUAL && n==sizeof(manual_t) && (p[12]&2)) safety_request_estop(0);
    if(HAL_GetTick()-ms>RK_LINK_TIMEOUT_MS) {
        a.code=BAD_STATE;
        if(!stream) rk_tx_ack(port,a);
        return;
    }
    uint8_t motion=(type==ARM_CMD && n==sizeof(arm_cmd_t) && p[0]>=ARM_SINGLE && p[0]<=ARM_HOME) ||
        (type==CHASSIS_MANUAL && n==sizeof(manual_t) && p[12]==1) ||
        (type==TRAJ_CTRL && n==sizeof(traj_ctrl_t) && (p[0]==1 || p[0]==4)) ||
        (type==SYS_CTRL && n==sizeof(sys_cmd_t) && p[0]==3);
    taskENTER_CRITICAL();
    uint8_t execute=transaction_new(ports+port,&a,p,n,ms,stream);
    if(execute && !port && diag_write(type,p,n)) {
        /* These two setters are synchronous. Never mutate configuration
         * when the associated ACK and immediate readback cannot be queued. */
        uint8_t code=rk_tx_ack_space()?dispatch(port,type,seq,p,n,ms):QUEUE_FULL;
        complete_ack(port,seq,type,code,0);
        taskEXIT_CRITICAL();
        return;
    }
    unsigned previous=owner;
    /* RkRxTask is the sole writer. Publish the watchdog before the
     * mailbox can become visible, without masking IRQs across planning. */
    if(execute && motion)
        owner=port && (!ports[0].valid || HAL_GetTick()-ports[0].last>RK_LINK_TIMEOUT_MS) ? 1U:0U;
    taskEXIT_CRITICAL();
    if(!execute) {
        if(!stream && a.code!=ACK_PENDING) rk_tx_ack(port,a);
        return;
    }
    uint8_t rc=dispatch(port,type,seq,p,n,ms);
    if(rc && motion) {
        taskENTER_CRITICAL();
        owner=previous;
        taskEXIT_CRITICAL();
    }
    if(!stream) complete_ack(port,seq,type,rc,0);
}

void rk_rx_poll(void)
{
    for(unsigned i=0;i<RK_PORTS;i++) {
        port_t *p=ports+i;
        rx_service(&p->dma,HAL_GetTick());
        for(unsigned k=0;k<RX_BYTES;k++) {
            uint8_t b;
            uint32_t ms;
            int status=rx_pop(&p->dma,&b,&ms);
            if(!status) break;
            if(status<0) p->parser.used=0;
            else r1_feed(&p->parser,i,b,ms,rk_receive);
        }
    }
}
void rk_rx_task(void *argument)
{
    (void)argument;
    uint32_t next=osKernelGetTickCount();
    for(;;) {
        safety_beat(SAFETY_BEAT_RKRX);
        rk_rx_poll();
        system_wait_period(&next,1);
    }
}
