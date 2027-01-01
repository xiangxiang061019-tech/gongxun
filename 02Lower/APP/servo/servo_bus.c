/* USART6 HX-30HM. One in-flight request. Only real replies may qualify
 * position, torque or grasp. Each axis has a one-element command mailbox. */
#include "servo/servo_bus.h"
#include "config/config_app.h"
#include "safety/safety_monitor.h"
#include "system/uart_dma.h"
#include "system/system_timing.h"
#include <string.h>
#include <stdlib.h>

enum { GRIP=1, TORQUE, BOUNDS, TRAY };
enum { GET_POS=1, GET_MA, GET_TORQUE, SET_TORQUE, SET_POS };
#define SERVO_TORQUE_MIDPOINT 0x80U /* Feetech STS/HX-30HM: write 0x80 to reg 40 sets current pos = 2048 */
typedef struct {
    uint32_t stamp,posted,command;
    uint16_t pos,load,target;
    uint8_t valid,err,moving,known,torque,target_valid;
    volatile uint8_t pending;
    servo_cmd_t cmd;
} joint_t;
static joint_t j[2];
static struct {
    uint32_t deadline,quiet,next,current_ms,since;
    uint16_t closed,open,current,reserved_pos;
    uint8_t claimed,issued,tray_poll;
    uint8_t id,op,value,step,cal,qualified,ok,used,current_valid;
    uint8_t buf[20];
} bus;
static rx_dma_t rx;
static tx_dma_t tx;
SRAM_DMA uint8_t servo6_rx_dma[64],servo6_tx_dma[16];

void servo_rx_chunk(uint16_t end) { rx_event(&rx,end); }
void servo_rx_error(void) { rx.restart=1; }
void servo_tx_complete(void) { tx.busy=0; }
void servo_tx_error(void) { tx.error=1; }
void servo_tx_aborted(void) { tx.error=1; }
void servo_rx_aborted(void) { rx.abort.completed=1; }

void servo_init(void)
{
    memset(&bus,0,sizeof(bus));
    memset(j,0,sizeof(j));
    bus.next=bus.quiet=HAL_GetTick();
    tx_open(&tx,&huart6,servo6_tx_dma);
    rx_open(&rx,&huart6,servo6_rx_dma,sizeof(servo6_rx_dma));
}

static uint8_t fresh(const joint_t *a,uint32_t now)
{
    return a->valid && !a->err && now-a->stamp<=(a==&j[1]?50U:45U);
}
uint8_t servo_online(void) { return fresh(j,HAL_GetTick()); }
uint8_t servo_grasp_ok(void)
{
    return bus.ok && !j[0].pending && !rx.restart && !tx.error && !safety_is_estop() &&
           fresh(j,HAL_GetTick()) && j[0].known && j[0].torque;
}

/* HX id 2. At both the phase transition and the final UART3 TX guard
 * evaluate a single coherent sample. A SET_POS ACK is not a position. */
uint8_t servo_tray_ready(uint16_t target_pos)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    const joint_t *a=&j[1];
    uint8_t ready=target_pos<=4095 && a->valid && !a->err && !a->pending &&
        !a->moving && a->known && a->torque && !rx.restart && !tx.error &&
        !safety_is_estop() && HAL_GetTick()-a->stamp<=50U &&
        abs((int)a->pos-(int)target_pos)<=12 &&
        (!a->target_valid || abs((int)a->pos-(int)a->target)<=12);
    __set_PRIMASK(key);
    return ready;
}

/* Reserve only the tray. A matching pre-rotation already in the mailbox
 * belongs to its original sender and does not need a second write. */
uint8_t servo_tray_claim(uint16_t pos)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    uint8_t ok=pos<=4095 && !bus.claimed && !safety_is_estop() &&
        (j[1].pending ? (j[1].cmd.cmd==TRAY && j[1].cmd.pos==pos) :
         !(bus.id==SERVO_TRAY_ID && bus.op>=SET_TORQUE));
    if(ok) { bus.claimed=1; bus.issued=0; bus.reserved_pos=pos; }
    __set_PRIMASK(key);
    return ok;
}

uint8_t servo_tray_start(uint16_t pos,uint16_t speed)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    joint_t *a=&j[1];
    uint8_t ok=bus.claimed && bus.reserved_pos==pos && !safety_is_estop();
    if(ok && a->pending) ok=a->cmd.cmd==TRAY && a->cmd.pos==pos;
    else if(ok && !servo_tray_ready(pos)) {
        a->cmd=(servo_cmd_t){.cmd=TRAY,.id=SERVO_TRAY_ID,.pos=pos,.spd=speed};
        a->posted=HAL_GetTick();
        a->target_valid=0;
        a->pending=bus.issued=1;
    }
    __set_PRIMASK(key);
    return ok;
}

void servo_tray_release(void)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(bus.claimed && bus.issued && j[1].pending) {
        /* Preserve pending/target tracking if SET_POS is already in flight on USART6. */
        if(!(bus.id==SERVO_TRAY_ID && bus.op==SET_POS)) {
            j[1].pending=0;
            j[1].valid=0;
        }
    }
    bus.claimed=bus.issued=0;
    __set_PRIMASK(key);
}

/* A missing grasp confirmation is ambiguous. Only a settled jaw at a
 * calibrated end point, with recent low load AND current, permits ZV. */
uint8_t servo_empty_confirmed(void)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    uint32_t now=HAL_GetTick();
    int closed=abs((int)j->pos-bus.closed),open=abs((int)j->pos-bus.open);
    uint8_t ok=bus.cal && !bus.ok && !j->moving && !j->pending &&
        !rx.restart && !tx.error && !safety_is_estop() && fresh(j,now) &&
        now-j->stamp<=20 && j->known && j->torque && j->target_valid &&
        now-j->command>=10 && (int32_t)(j->stamp-j->command)>=0 &&
        (int32_t)(bus.current_ms-j->command)>=0 &&
        abs((int)j->target-j->pos)<(int)SERVO_GRASP_GAP_RAW &&
        (closed<(int)SERVO_GRASP_GAP_RAW || open<(int)SERVO_GRASP_GAP_RAW) &&
        j->load<SERVO_GRASP_LOAD && bus.current_valid &&
        now-bus.current_ms<=20 && bus.current<SERVO_GRASP_CURRENT_MA;
    __set_PRIMASK(irq);
    return ok;
}

static void clear_grasp(void) { bus.ok=bus.qualified=bus.current_valid=0; }

uint8_t servo_dispatch(const servo_cmd_t *c)
{
    uint8_t midpoint=(c->cmd==TORQUE && c->torque==SERVO_TORQUE_MIDPOINT);
    uint8_t valid_id=(c->cmd==TRAY) ? (c->id==2) :
                     midpoint ? (c->id==1 || c->id==2) : (c->id==1);
    if(c->cmd<GRIP || c->cmd>TRAY || !valid_id ||
       c->flags || c->res[0] || c->res[1] || c->res[2] || c->pos>4095 ||
       (c->cmd==TORQUE && c->torque>1 && !midpoint)) return BAD_PARAM;
    joint_t *a=j+c->id-1;
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    uint8_t rc=ACK_OK;
    if(a->pending || (c->id==SERVO_TRAY_ID &&
       (bus.claimed || (bus.id==SERVO_TRAY_ID && bus.op>=SET_TORQUE)))) rc=BUSY;
    else if(c->cmd==BOUNDS) {
        if(c->spd>4095 || abs((int)c->spd-c->pos)<(int)SERVO_CAL_MIN_DELTA_RAW) rc=BAD_PARAM;
        else { bus.closed=c->pos; bus.open=c->spd; bus.cal=1; clear_grasp(); }
    } else if(safety_is_estop()) rc=BAD_STATE;
    else if(c->cmd==TORQUE && c->torque==1 && a->known && a->torque && !rx.restart && !tx.error) {
        /* Idempotent enable leaves the current grasp qualification intact. */
    } else {
        if(c->id==SERVO_ID) clear_grasp();
        a->posted=HAL_GetTick();
        a->cmd=*c;
        a->target_valid=0;
        a->pending=1;
    }
    __set_PRIMASK(irq);
    return rc;
}

uint8_t servo_set_aux_position(uint8_t id,uint16_t pos,uint16_t speed,uint16_t ms)
{
    (void)ms;
    return servo_dispatch(&(servo_cmd_t){.cmd=TRAY,.id=id,.pos=pos,.spd=speed})==ACK_OK;
}

static void check_grasp(uint32_t now)
{
    int sign=bus.open>=bus.closed?1:-1;
    int gap=sign*((int)j->pos-bus.closed),span=sign*((int)bus.open-bus.closed);
    int tol=SERVO_GRASP_GAP_RAW;
    uint8_t effort=j->load>=SERVO_GRASP_LOAD ||
        (bus.current_valid && now-bus.current_ms<=20 && bus.current>=SERVO_GRASP_CURRENT_MA);
    if(!bus.cal || !j->target_valid || j->pending || !fresh(j,now) || j->moving ||
       !j->known || !j->torque || abs((int)j->target-bus.closed)>tol ||
       gap<tol || gap>=span-tol || !effort || safety_is_estop()) {
        bus.qualified=bus.ok=0;
    } else if(!bus.qualified) {
        bus.since=now;
        bus.qualified=1;
    } else if(now-bus.since>=6 && now-j->command>=10) bus.ok=1;
}

static uint16_t le(const uint8_t *p) { return (uint16_t)(p[0]+256U*p[1]); }
static uint8_t checksum(const uint8_t *p,unsigned n)
{
    uint8_t c=0xff;
    for(unsigned i=2;i<n;i++) c=(uint8_t)(c-p[i]);
    return c;
}

static void failed(uint32_t now)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(bus.op) {
        joint_t *a=j+bus.id-1;
        a->err=1;
        a->valid=0;
        a->known=0;
        a->target_valid=0;
        if(bus.op>=SET_TORQUE) a->pending=0;
        if(bus.id==1) clear_grasp();
    }
    bus.used=bus.op=0;
    bus.quiet=now+3; /* discard late echoes before another write */
    __set_PRIMASK(key);
}

static void reply(const uint8_t *p,uint32_t now)
{
    if(!bus.op || p[2]!=bus.id || (int32_t)(now-bus.deadline)>0) return;
    unsigned len=bus.op==GET_POS ? 13:bus.op==GET_MA ? 4:bus.op==GET_TORQUE ? 3:2;
    if(p[4]) { failed(now); return; }
    if(p[3]!=len) return;
    const uint8_t *d=p+5;
    joint_t *a=j+bus.id-1;
    switch(bus.op) {
    case GET_POS:
        if(le(d)>4095 || d[9]) { failed(now); return; }
        a->pos=le(d);
        a->load=le(d+4)&1023;
        a->moving=d[10]!=0;
        a->stamp=now; a->valid=1; a->err=0;
        if(bus.id==1) check_grasp(now);
        break;
    case GET_MA: bus.current=le(d)&32767; bus.current_ms=now; bus.current_valid=1; break;
    case GET_TORQUE:
        a->known=1; a->torque=d[0]==1;
        if(!a->torque && bus.id==1) clear_grasp();
        break;
    case SET_TORQUE:
        if(bus.value==SERVO_TORQUE_MIDPOINT) {
            a->valid=0; a->known=0; a->err=0; a->target_valid=0;
            if(bus.id==1) clear_grasp();
            bus.quiet=now+25; /* allow EEPROM midpoint offset write to settle */
        } else {
            a->known=1; a->torque=bus.value;
        }
        if(a->cmd.cmd==TORQUE) a->pending=0;
        break;
    case SET_POS:
        a->target=a->cmd.pos;
        a->command=now;
        a->target_valid=1;
        a->pending=0;
        if(bus.id==1) clear_grasp();
        else a->valid=0; /* wait for a post-command position packet */
        break;
    }
    bus.op=0;
}

static void parse(uint8_t b,uint32_t ms)
{
    uint8_t *p=bus.buf;
    p[bus.used++]=b;
    while(bus.used) {
        if(p[0]==255 && (bus.used<2 || p[1]==255) &&
           (bus.used<3 || p[2]==1 || p[2]==2)) {
            if(bus.used<4) return;
            unsigned n=p[3]+4;
            if(n>=6 && n<=sizeof(bus.buf)) {
                if(bus.used<n) return;
                if(checksum(p,n-1)==p[n-1]) {
                    uint32_t irq=__get_PRIMASK();
                    __disable_irq();
                    reply(p,ms);
                    __set_PRIMASK(irq);
                    bus.used=0;
                    return;
                }
            }
        }
        memmove(p,p+1,--bus.used); /* FF FF FF ID keeps the last FF pair */
    }
}

static void send(uint8_t id,uint8_t op,uint32_t now)
{
    const servo_cmd_t *c=&j[id-1].cmd;
    uint8_t p[13]={255,255,id,4,2,56,11};
    if(op==GET_MA) { p[5]=69; p[6]=2; }
    if(op==GET_TORQUE) { p[5]=40; p[6]=1; }
    if(op==SET_TORQUE) { p[4]=3; p[5]=40; p[6]=bus.value=(uint8_t)(c->cmd==TORQUE ? c->torque:1); }
    if(op==SET_POS) {
        p[3]=9; p[4]=3; p[5]=42;
        p[6]=(uint8_t)c->pos; p[7]=(uint8_t)(c->pos>>8);
        p[10]=(uint8_t)c->spd; p[11]=(uint8_t)(c->spd>>8);
    }
    unsigned n=4+p[3];
    p[n-1]=checksum(p,n-1);
    uint32_t t=HAL_GetTick();
    (void)now;
    bus.id=id; bus.op=op;
    bus.deadline=t+((op==SET_TORQUE && bus.value==SERVO_TORQUE_MIDPOINT) ? 60U : 4U);
    bus.next=t+SERVO_POLL_PERIOD_MS;
    if((op>=SET_TORQUE && safety_is_estop()) || !tx_send(&tx,p,(uint16_t)n,t)) failed(t);
}

void servo_poll(uint32_t now)
{
    if(rx.restart || tx.error) { failed(now); clear_grasp(); j[0].known=j[1].known=0; }
    rx_service(&rx,now);
    uint8_t b;
    uint32_t ms;
    int rc;
    while((rc=rx_pop(&rx,&b,&ms))) {
        if(rc<0) { failed(now); continue; }
        if(bus.op) parse(b,ms);
    }
    if(bus.op && (int32_t)(now-bus.deadline)>=0) failed(now);
    if(safety_is_estop()) {
        j[0].pending=j[1].pending=j[0].target_valid=0;
        clear_grasp();
    }
    for(unsigned i=0;i<2;i++) if(j[i].valid && now-j[i].stamp>(i?50U:45U)) {
        j[i].known=j[i].valid=0;
        if(!i) clear_grasp();
    }
    if(!tx_ready(&tx,now) || bus.op || rx.restart ||
       (int32_t)(now-bus.quiet)<0 || (int32_t)(now-bus.next)<0) return;
    bus.quiet=now;
    bus.used=0;
    /* Serialize mailbox consumption with ARM_STOP/release and a new
     * claimant. No DMA recovery in this short write-side critical region. */
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(rx.restart || tx.error || tx.busy) { __set_PRIMASK(key); return; }
    for(unsigned i=0;i<2;i++) if(j[i].pending) {
        uint32_t lim=(j[i].cmd.cmd==TORQUE && j[i].cmd.torque==SERVO_TORQUE_MIDPOINT) ? 140U : 60U;
        if((int32_t)(now-j[i].posted)>(int32_t)lim) { j[i].pending=0; j[i].err=1; continue; }
        send((uint8_t)(i+1),(j[i].cmd.cmd==TORQUE || !j[i].known || !j[i].torque)
            ? SET_TORQUE:SET_POS,now);
        __set_PRIMASK(key);
        return;
    }
    __set_PRIMASK(key);
    /* Gripper cadence stays at 4 ms. Spend one tray slot in four
     * checking actual torque, with <=16 ms between position reads. */
    uint8_t step=bus.step++&3;
    if(step==1) send(1,!j[0].known ? GET_TORQUE:GET_MA,now);
    else if(step==3) send(2,(!j[1].known || (++bus.tray_poll&3U)==0) ? GET_TORQUE:GET_POS,now);
    else send(1,GET_POS,now);
}

void servo_snapshot(robot_state_t *s,diag_t *d)
{
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    if(s) {
        uint32_t now=HAL_GetTick();
        for(unsigned i=0;i<2;i++) {
            joint_t *a=j+i;
            uint8_t f=fresh(a,now)?3:0;
            f|=(a->moving?4:0)|((a->known && a->torque)?8:0)|(a->err?16:0);
            if(i) {
                uint32_t age=(now-a->stamp)/10;
                s->tray_pos=a->pos; s->tray_flags=f;
                s->tray_age_10ms=(!a->valid || age>=255)?255:(uint8_t)age;
            } else {
                s->grip_pos=a->pos; s->grip_flags=f|(servo_grasp_ok()?32:0);
                uint32_t pct=(a->load*100U+500U)/1000U;
                s->grip_load_pct=pct>100?100:(uint8_t)pct;
            }
        }
    }
    if(d) { d->grip_closed_raw=bus.closed; d->grip_open_raw=bus.open; }
    __set_PRIMASK(irq);
}

void servo_task(void *argument)
{
    (void)argument;
    uint32_t next=osKernelGetTickCount();
    for(;;) {
        safety_beat(SAFETY_BEAT_SERVO);
        servo_poll(HAL_GetTick());
        system_wait_period(&next,1);
    }
}
