#include "ops/ops_link.h"
#include "nav/motion.h"
#include "rk/rk_link.h"
#include "system/uart_dma.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <math.h>

SRAM_DMA uint8_t ops2_rx_dma[256],ops2_tx_dma[38];
static rx_dma_t rx;
static tx_dma_t tx;
static parser_t parser;
static ops_sample_t samples[4],latest;
static uint8_t count,first,have_pose;
static uint32_t link_rx_ms;
static uint8_t link_seen;
static uint16_t latest_ops_flags;
static float mount_yaw_offset;
enum { OPS_BUSY_CAL=1U<<6 };
static uint16_t next_seq,scale_id;
static float sx,sy;
static uint32_t drops;
static struct {
    uint8_t active,sent,acked,port;
    uint16_t seq,req,old_epoch,expected;
    uint32_t deadline,sent_ms;
    ops_cmd_t cmd;
} pending;

void ops_link_init(void)
{
    first=count=have_pose=0;
    link_rx_ms=link_seen=latest_ops_flags=0;
    mount_yaw_offset=0.f;
    memset(&latest,0,sizeof(latest));
    pending.active=0;
    drops=0; sx=sy=1; scale_id=0;
    memset(&parser,0,sizeof(parser));
    rx_open(&rx,&huart2,ops2_rx_dma,sizeof(ops2_rx_dma));
    tx_open(&tx,&huart2,ops2_tx_dma);
}
void ops_link_rx_event(uint16_t end) { rx_event(&rx,end); }
void ops_link_uart_error(void) { rx.restart=1; }
void ops_link_tx_complete(void) { tx.busy=0; }
void ops_link_tx_aborted(void) { tx.error=1; }
void ops_link_rx_aborted(void) { rx.abort.completed=1; }
uint16_t ops_drops(void) { return sat16(drops+rx.loss+parser.bad_crc+parser.bad_len); }

static uint8_t needs_epoch(void) { return pending.cmd.cmd==1 || pending.cmd.cmd==2 || pending.cmd.cmd==3; }
uint8_t ops_referencing(void)
{
    taskENTER_CRITICAL();
    uint8_t hold=(pending.active && (needs_epoch() || pending.cmd.cmd==4)) ||
                 (link_seen && (latest_ops_flags & OPS_BUSY_CAL));
    taskEXIT_CRITICAL();
    return hold;
}

static void set_mount(float rad)
{
    if(isfinite(rad) && fabsf(rad)<=8.f*RAD) mount_yaw_offset=rad;
}

void ops_mount_from_begin(const traj_begin_t *h)
{
    if(h->x_sign==1 && h->y_sign==1 && h->yaw_sign==1) {
        taskENTER_CRITICAL();
        set_mount(h->yaw_offset);
        taskEXIT_CRITICAL();
    }
}

uint8_t ops_request(const ops_cmd_t *cmd,unsigned port,uint16_t seq,uint8_t stationary)
{
    if(!cmd->cmd || cmd->cmd>6 || cmd->res) return BAD_PARAM;
    float pair[3];
    if(cmd->cmd==6) {
        memcpy(pair,cmd->arg,sizeof(pair));
        for(unsigned i=0;i<2;i++) if(!(pair[i]>=.90f && pair[i]<=1.10f)) return BAD_PARAM;
    }
    uint8_t result=ACK_PENDING;
    taskENTER_CRITICAL();
    uint32_t now=HAL_GetTick();
    if(pending.active) result=BUSY;
    else if(cmd->cmd<=2 && (!link_seen || now-link_rx_ms>250U ||
              (latest_ops_flags & OPS_BUSY_CAL))) result=OPS_FAULT;
    else if(cmd->cmd!=5 && !stationary) result=BUSY;
    else if(cmd->cmd==6) {
        sx=pair[0]; sy=pair[1]; ++scale_id;
        set_mount(pair[2]);
        count=0;
        result=ACK_OK;
    } else {
        pending.cmd=*cmd;
        pending.port=(uint8_t)port;
        pending.req=seq;
        pending.seq=++next_seq;
        pending.old_epoch=latest.pose.epoch_id;
        pending.deadline=now+(cmd->cmd==4 ? 15000U : 500U);
        pending.sent=pending.acked=0;
        pending.active=1;
    }
    taskEXIT_CRITICAL();
    return result;
}

/* Caller holds the task critical section. Only a committed chassis estimate
 * may resolve a successful reference change, regardless of ACK/pose order. */
static void finish(uint8_t code,int32_t detail)
{
    complete_ack(pending.port,pending.req,OPS_CTRL,code,detail);
    pending.active=0;
}

static void enqueue(ops_sample_t s)
{
    if(count==4) { first=(first+1)&3; --count; ++drops; }
    samples[(first+count++)&3]=s;
}

void ops_receive(unsigned port,uint8_t type,uint16_t seq,const uint8_t *p,uint16_t n,uint32_t ms,uint8_t good)
{
    (void)port;
    if(!good) return;
    if(type==OPS_ACK && n==sizeof(ops_ack_t)) {
        ops_ack_t a;
        memcpy(&a,p,n);
        taskENTER_CRITICAL();
        if(pending.active && pending.sent && !pending.acked && a.req_seq==pending.seq &&
           a.cmd==pending.cmd.cmd && (int32_t)(ms-pending.sent_ms)>=0) {
            if(a.status) finish(OPS_FAULT,a.status);
            else if(!needs_epoch()) {
                /* The start ACK can precede the first busy POSE. Hold
                 * until a later POSE explicitly clears the flag. */
                if(a.cmd==4) {
                    link_seen=1;
                    latest_ops_flags|=OPS_BUSY_CAL;
                }
                finish(ACK_OK,a.epoch_id);
            }
            else if(a.epoch_id==pending.old_epoch) finish(OPS_FAULT,a.epoch_id);
            else {
                pending.acked=1;
                pending.expected=a.epoch_id;
                count=0;
                if(have_pose && latest.pose.epoch_id==a.epoch_id &&
                   (int32_t)(latest.rx_ms-pending.sent_ms)>=0) enqueue(latest);
            }
        }
        taskEXIT_CRITICAL();
        return;
    }
    if(type!=OPS_POSE || n!=sizeof(ops_pose_t)) { ++drops; return; }
    ops_pose_t m;
    memcpy(&m,p,n);
    taskENTER_CRITICAL();
    link_rx_ms=ms;
    link_seen=1;
    latest_ops_flags=m.flags;
    if(!(m.flags&1U) || !m.epoch_id || m.x_cmm>100000000 || m.x_cmm< -100000000 || m.y_cmm>100000000 || m.y_cmm< -100000000) {
        ++drops;
    } else if(have_pose && ms-latest.rx_ms<500U &&
       ((int16_t)(m.epoch_id-latest.pose.epoch_id)<0 ||
        (m.epoch_id==latest.pose.epoch_id && ((int32_t)(m.tick_ms-latest.pose.tick_ms)<=0 ||
         (int16_t)(seq-latest.seq)<=0)))) {
        ++drops;
    } else {
        latest=(ops_sample_t){m,ms,seq,scale_id,sx,sy,mount_yaw_offset};
        have_pose=1;
        if(pending.active && needs_epoch()) {
            if(pending.acked && pending.expected==m.epoch_id) enqueue(latest);
        } else enqueue(latest);
    }
    taskEXIT_CRITICAL();
}

uint8_t ops_take(ops_sample_t *out)
{
    taskENTER_CRITICAL();
    uint8_t ok=count!=0;
    if(ok) { *out=samples[first]; first=(first+1)&3; --count; }
    taskEXIT_CRITICAL();
    return ok;
}

void ops_committed(const ops_sample_t *s)
{
    taskENTER_CRITICAL();
    if(pending.active && pending.acked && s->pose.epoch_id==pending.expected &&
       HAL_GetTick()-s->rx_ms<=60U) finish(ACK_OK,pending.expected);
    taskEXIT_CRITICAL();
}

void ops_link_poll(void)
{
    uint8_t b,frame[38];
    uint32_t ms,now=HAL_GetTick();
    rx_service(&rx,now);
    for(unsigned i=0;i<RX_BYTES;i++) {
        int res=rx_pop(&rx,&b,&ms);
        if(!res) break;
        if(res<0) parser.used=0;
        else r1_feed(&parser,0,b,ms,ops_receive);
    }
    if(tx_ready(&tx,now) && pending.active && !pending.sent) {
        r1_encode(frame,OPS_CMD,pending.seq,&pending.cmd,sizeof(pending.cmd));
        pending.sent_ms=now;
        pending.sent=tx_send(&tx,frame,sizeof(frame),now);
    }
    taskENTER_CRITICAL();
    if(pending.active && (int32_t)(now-pending.deadline)>=0) finish(OPS_FAULT,-1);
    taskEXIT_CRITICAL();
}
