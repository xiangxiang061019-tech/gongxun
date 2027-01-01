/* UART4 <-> real peer tasks <-> USART2. No port device is opened.
 * Host time is in milliseconds. The mocked peripheral boundary supplies an
 * idle robot, homed encoder feedback, HX replies and a stationary OPS. */
#include "fixtures/F429-V6.2/tests/mock_hal.h"
#include "system/system_init.h"
#include "fixtures/F429-V6.2/APP/arm/arm_internal.h"
#include "fixtures/F429-V6.2/APP/chassis/chassis_control.c"
#include "fixtures/F429-V6.2/APP/motor_bus/motor_bus_chassis.c"
#include "fixtures/F429-V6.2/APP/motor_bus/motor_bus_x42s.c"
#include "fixtures/F429-V6.2/APP/rk/rk_rx.c"
/* Inject an RX task at the exact unlock between the ACK queue check
 * and selecting telemetry. Unmodified peer sources, mock scheduler only. */
static uint8_t pending_rx[128];
static int pending_n;
void plant_rx(const uint8_t *wire,int n);
static void release_tx(const char *caller) {
    assert(critical_depth>0);
    --critical_depth;
    if(!critical_depth && pending_n && strcmp(caller,"service")==0){
        int n=pending_n;
        pending_n=0;
        plant_rx(pending_rx,n);
    }
}
#undef taskEXIT_CRITICAL
#define taskEXIT_CRITICAL() release_tx(__func__)
#include "fixtures/F429-V6.2/APP/rk/rk_tx.c"
void plant_preempt(const uint8_t *wire,int n) {
    assert(n>=10 && n<=(int)sizeof pending_rx && !pending_n);
    memcpy(pending_rx,wire,(size_t)n);
    pending_n=n;
}
static int pd1;
void plant_pd1(int value){ pd1=value; }

extern uint8_t Ops_pack(uint8_t*,uint8_t,uint16_t,const void*);
extern int board_decode(const uint8_t*,int,void*);
extern void sample_servos(void);
static uint16_t epoch,previous,seq;
static unsigned due,requests,ack_at,delay;
static uint16_t command;
static int pose_error;
static double kept[2];
static uint8_t pending_zero;
static unsigned proof;

static void motors(void){
    ready=stopped=1;
    init_pending=stop_pending=reset_pending=settling=faulted=0;
    group=GROUP_IDLE;
    axis_cache[5].position_valid=1;
    axis_cache[5].position=g[0].pos_tenths;
    axis_cache[5].position_ms=now;
    axis_cache[6].position_valid=1;
    axis_cache[6].position=0;
    axis_cache[6].position_ms=now;
    for(unsigned i=1;i<=4;i++){
        axis_cache[i].rpm_valid=1;
        axis_cache[i].rpm_ms=now;
        axis_cache[i].rpm_x10=0;
    }
    sample_servos();
}

static void send_ops(unsigned type,const void *p){
    uint8_t packet[48];
    int n=Ops_pack(packet,type,++seq,p);
    assert(n>0);
    inject(2,packet,5);
    inject(2,packet+5,n-5);
    ops_link_poll();
}

void plant_init(unsigned base_epoch,unsigned ack_delay,int err_cmm){
    now=100;
    pd1=-1;
    pending_n=0;
    memset(io,0,sizeof(io));
    rk_link_init(); rk_tx_init(); ops_link_init(); safety_init();
    chassis_init(); arm_init(); servo_init();
    previous=epoch=(uint16_t)base_epoch;
    seq=65510;
    delay=ack_delay;
    requests=ack_at=due=proof=0;
    pose_error=err_cmm;
    pending_zero=0;
    for(unsigned i=0;i<3;i++){
        float original[3]={134.f,0.f,90.f};
        g[i]=(arm_axis_rt_t){.homed=1,.state=ARM_STATE_READY,.pos_mm=original[i],
                            .target_mm=original[i],.pos_tenths=arm_mm_to_tenths(i,original[i])};
    }
    motors();
}
unsigned plant_now(void){ return now; }
unsigned plant_commands(void){ return requests; }
unsigned plant_proof(void){ return proof; }
void plant_rx(const uint8_t *wire,int n){
    if(n>=10 && wire[3]==OPS_CTRL && wire[8]==1 && !pending_zero){
        pending_zero=1;
        kept[0]=drive.ekf.x[5];
        kept[1]=drive.ekf.P[5][5];
    }
    inject(4,wire,3);
    inject(4,wire+3,n-3);
    rk_rx_poll();
}
static void ops_update(void){
    if(due && now==due){
        due=0;
        if(++epoch==0)epoch=1;
    }
    if(ack_at && now==ack_at){
        ack_at=0;
        ops_ack_t ack={.req_seq=command,.cmd=1,.epoch_id=epoch,.flags=0xbb,
                       .cal={1,1,.78539816f,2.35619449f,0,0}};
        send_ops(OPS_ACK,&ack);
    }
    if(now%10==0){
        ops_pose_t pose={now,epoch,0xbb,epoch==previous?12345:pose_error,
            epoch==previous?-6789:0,epoch==previous?21000:0,0,15,-20,6};
        send_ops(OPS_POSE,&pose);
    }
    ops_link_poll();
    if(io[2].starts!=requests){
        ops_cmd_t cmd={0};
        int req=board_decode(io[2].wire,io[2].n,&cmd);
        assert(req>=0 && cmd.cmd==1);
        command=(uint16_t)req;
        due=now+2;
        ack_at=now+2+delay;
        requests=io[2].starts;
    }
}

int plant_step(int limit,uint8_t *out){
    while(limit-->0){
        now++;
        motors();
        ops_update();
        if(now%5==0){
            if(pending_zero){
                kept[0]=drive.ekf.x[5];
                kept[1]=drive.ekf.P[5][5];
            }
            if(pd1>=0){
                for(unsigned i=0;i<SAFETY_BEAT_COUNT;i++) safety_beat(i);
                safety_sample(now,(unsigned)pd1);
            }
            chassis_poll(now);
            if(pending_zero && drive.ekf.epoch!=previous){
                /* At the *reset* boundary, not after a subsequent update. */
                proof=((double)drive.ekf.x[5]==kept[0]) |
                      (((double)drive.ekf.P[5][5]==kept[1])<<1);
                pending_zero=0;
            }
        }
        unsigned start=io[4].starts;
        rk_tx_poll(now);
        assert(!mask && !critical_depth);
        if(io[4].starts!=start){
            memcpy(out,io[4].wire,io[4].n);
            return io[4].n;
        }
    }
    return 0;
}
