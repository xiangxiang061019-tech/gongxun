/* Whole application, fake clock/IRQ/DMA. No UART device is opened. */
#include "mock_hal.h"
#include "system/system_init.h"
#include "../APP/arm/arm_internal.h"
#include "../APP/chassis/chassis_control.c"
#include "../APP/motor_bus/motor_bus_chassis.c"
static int expected_owner=-1;
static uint8_t test_manual_dispatch(const manual_t *c,uint32_t stamp);
#define chassis_manual test_manual_dispatch
#include "../APP/rk/rk_rx.c"
#undef chassis_manual
static uint8_t test_manual_dispatch(const manual_t *c,uint32_t stamp)
{
    if(expected_owner>=0) assert(owner==(unsigned)expected_owner && rk_online(now));
    return chassis_manual(c,stamp);
}

extern uint8_t Ops_pack(uint8_t*,uint8_t,uint16_t,const void*);
extern int peer_cmd(const uint8_t*,unsigned,void*);
static uint8_t packet[R1_WIRE];
static uint16_t peer_seq=65000;

static void issue(unsigned id,uint8_t type,uint16_t seq,const void *p,uint16_t n)
{
    unsigned len=r1_encode(packet,type,seq,p,n);
    assert(len>0);
    inject(id,packet,3); inject(id,packet+3,len-3);
    rk_rx_poll();
    assert(!critical_depth && !mask);
}
static cmd_ack_t expect(unsigned id,uint16_t seq,unsigned type,int status)
{
    unsigned start=io[id].starts;
    rk_tx_poll(now);
    cmd_ack_t ack;
    memcpy(&ack,io[id].wire+8,sizeof(ack));
    if(io[id].starts!=start+1 || io[id].wire[3]!=CMD_ACK || seq!=ack.req_seq ||
       type!=ack.req_type || ack.code!=status) {
        fprintf(stderr,"port=%u want seq=%u type=%u code=%d got %u/%u/%u now=%u n=%u\n",
            id,seq,type,status,ack.req_seq,ack.req_type,ack.code,now,io[id].starts-start);
        assert(0);
    }
    return ack;
}

static void pose(uint16_t epoch,int32_t x,int32_t y,int32_t yaw)
{
    ops_pose_t o={now,epoch,0xbb,x,y,yaw,0,15,-20,8};
    int n=Ops_pack(packet,OPS_POSE,++peer_seq,&o);
    assert(n==38);
    inject(2,packet,5); inject(2,packet+5,n-5);
    ops_link_poll();
}
static void peer_ack(int seq,int cmd,unsigned epoch,unsigned status)
{
    ops_ack_t a={.req_seq=(uint16_t)seq,.cmd=(uint8_t)cmd,.status=(uint8_t)status,
                 .epoch_id=(uint16_t)epoch,.flags=0xbb,.cal={1,1,.78f,2.36f,0,0}};
    int len=Ops_pack(packet,OPS_ACK,++peer_seq,&a);
    assert(len==42);
    inject(2,packet,len);
    ops_link_poll();
}

static void ops_test(void)
{
    assert(sizeof(((rx_dma_t*)0)->mark)==128);
    for(int i=1;i<=1000;i++) {
        now+=10;
        pose(2,12345,-6789,90000);
        chassis_poll(now);
        assert(drive.ekf.accepted==(unsigned)i);
    }
    assert(drive.ekf.accepted==1000 && ops_drops()==0);
    assert(fabsf(drive.ekf.x[0]-.12345f)<1e-6f);
    for(int i=0;i<5;i++) { now+=10; pose(2,12345,-6789,90000); }
    chassis_poll(now);
    assert(drive.ekf.accepted==1004 && ops_drops()==1);
    printf("OPS V3.1 real codec 1000/1000 at 100 Hz, 1000 chassis ticks, 16-bit wrap, FIFO overflow 1/5\n");
    ops_cmd_t c={.cmd=1},copy;
    for(unsigned k=0;k<2;k++) {
        uint16_t seq=(uint16_t)(7+k),epoch=(uint16_t)(k+3);
        unsigned start=io[4].starts;
        issue(4,OPS_CTRL,seq,&c,sizeof(c));
        assert(ops_referencing());
        ops_link_poll();
        int ext=peer_cmd(io[2].wire,io[2].n,&copy);
        assert(ext>0 && !memcmp(&c,&copy,sizeof(c)));
        issue(4,OPS_CTRL,seq,&c,sizeof(c));
        ops_link_poll();
        assert(io[2].starts==k+1);
        peer_ack(ext+1,1,epoch,0);
        if(!k) peer_ack(ext,1,epoch,0);
        now+=10;
        pose(epoch,0,0,0);
        if(k) {
            chassis_poll(now);
            assert(drive.ekf.epoch!=epoch);
            peer_ack(ext,1,epoch,0);
        }
        assert(ops_referencing() && io[4].starts==start);
        now+=10;
        pose(epoch,0,0,0); /* second packet before this chassis release */
        drive.ekf.x[5]=-.00935f; drive.ekf.P[5][5]=.0000023f;
        drive.ekf.x[3]=.15f; drive.ekf.x[4]=-.32f;
        memset(&drive.adrc,3,sizeof(drive.adrc));
        drive.history.count=3;
        chassis_poll(now);
        assert(drive.ekf.epoch==epoch && drive.ekf.x[5]==-.00935f && drive.ekf.P[5][5]==.0000023f);
        assert(!drive.ekf.x[0] && !drive.ekf.x[1] && !drive.ekf.x[3] && !drive.ekf.x[4]);
        assert(!drive.history.count && !memcmp(&drive.adrc,&(ladrc_t){0},sizeof(drive.adrc)));
        assert(!ops_referencing());
        assert(expect(4,seq,OPS_CTRL,0).detail==epoch);
        issue(4,OPS_CTRL,seq,&c,sizeof(c));
        assert(expect(4,seq,OPS_CTRL,0).detail==epoch && !ops_referencing());
        for(int j=0;j<6;j++) assert(!drive.ekf.P[5][j] || j==5);
    }
    puts("ZERO_ORIGIN ACK first + EPOCH first, no stale command, zero pulse, bias/variance bit-exact, Smith/LESO zero");
    c.cmd=6;
    float kxy[]={.89f,1.0f};
    memcpy(c.arg,kxy,8);
    issue(4,OPS_CTRL,9,&c,28);
    expect(4,9,OPS_CTRL,BAD_PARAM);
    kxy[0]=1.10f; kxy[1]=.9f;
    memcpy(c.arg,kxy,8);
    issue(4,OPS_CTRL,10,&c,28);
    expect(4,10,OPS_CTRL,ACK_OK);
    now+=10; pose(4,10000,12000,0); chassis_poll(now);
    robot_state_t s={0};
    chassis_snapshot(&s,NULL);
    assert(s.scale_x_x10000==11000 && s.scale_y_x10000==9000 && s.x_cmm==11000 && s.y_cmm==10800);
    c=(ops_cmd_t){.cmd=1};
    ctl.enabled=1;
    issue(4,OPS_CTRL,11,&c,28);
    expect(4,11,OPS_CTRL,BUSY);
    ctl.enabled=0;
    c.cmd=5;
    issue(4,OPS_CTRL,12,&c,28);
    ops_link_poll(); now+=501; ops_link_poll();
    assert(expect(4,12,OPS_CTRL,OPS_FAULT).detail==-1);
    for(int cmd=2;cmd<=5;cmd++) {
        c.cmd=(uint8_t)cmd;
        now+=10; pose(4,10000,12000,0); chassis_poll(now);
        issue(4,OPS_CTRL,20+cmd,&c,28);
        ops_link_poll();
        int v=peer_cmd(io[2].wire,io[2].n,&copy);
        assert(v>0 && copy.cmd==cmd && !memcmp(&copy,&c,sizeof(c)));
        peer_ack(v,cmd,4,cmd==2?3:0);
        expect(4,20+cmd,OPS_CTRL,cmd<=3?OPS_FAULT:ACK_OK); /* same epoch is invalid for cmd 3 */
        if(cmd==4) assert(ops_referencing()); /* start ACK, no busy POSE yet */
    }
}

static void tx_test(void)
{
    unsigned t=now;
    rk_tx_init();
    unsigned a=io[1].starts;
    for(unsigned i=0;i<1000;i++) { ++now; rk_tx_poll(now); }
    assert(now==t+1000 && io[1].starts==a);
    assert(io[4].types[ROBOT_STATE]==50 && io[4].types[DIAG_SNAPSHOT]==2);
    robot_state_t s;
    memcpy(&s,io[4].wire+8,sizeof(s));
    assert(s.tick_ms==now && s.proto_schema==0x202 && s.ops_epoch_id==4);
    sys_cmd_t c={.cmd=4,.arg=1};
    issue(1,SYS_CTRL,0xffff,&c,12);
    expect(1,0xffff,SYS_CTRL,0);
    for(unsigned i=0;i<1000;i++) { ++now; rk_tx_poll(now); }
    assert(io[1].types[ROBOT_STATE]>=50 && io[1].types[DIAG_SNAPSHOT]>=2);
    c.arg=0; issue(1,SYS_CTRL,0,&c,12);
    expect(1,0,SYS_CTRL,0);
    a=io[1].starts;
    for(unsigned i=0;i<100;i++) { ++now; rk_tx_poll(now); }
    assert(a==io[1].starts);
    for(unsigned i=0;i<17;i++) rk_tx_ack(1,(cmd_ack_t){.req_seq=i});
    assert(rk_tx_drops(1)==1 && !rk_tx_drops(0));
    for(unsigned i=0;i<16;i++) expect(1,i,0,0);
    io[1].refuse=1;
    rk_tx_ack(1,(cmd_ack_t){.req_seq=51});
    rk_tx_poll(++now);
    rk_tx_poll(++now);
    io[1].refuse=0;
    ++now;
    expect(1,51,0,0);
    assert(!rk_tx_drops(0));
    printf("UART4 50/2 Hz. USART1 silent/subscribed/silent. Per-port ACK overflow, retry and CRC PASS\n");
}

static void cache_test(void)
{
    rk_link_init(); rk_tx_init();
    sys_cmd_t c={.cmd=4,.arg=0};
    for(unsigned i=0;i<32;i++) {
        issue(4,SYS_CTRL,65520+i,&c,12);
        expect(4,65520+i,SYS_CTRL,0);
    }
    issue(4,SYS_CTRL,65519,&c,12);
    expect(4,65519,SYS_CTRL,CONFLICT);
    issue(4,SYS_CTRL,65520,&c,12);
    expect(4,65520,SYS_CTRL,0);
    c.arg=1;
    issue(4,SYS_CTRL,65520,&c,12);
    expect(4,65520,SYS_CTRL,CONFLICT);
    issue(1,SYS_CTRL,65520,&c,12);
    expect(1,65520,SYS_CTRL,0);
    now+=600;
    issue(4,SYS_CTRL,65520,&c,12);
    expect(4,65520,SYS_CTRL,0);
    unsigned n=r1_encode(packet,SYS_CTRL,65521,&c,12);
    packet[12]^=2; inject(4,packet,n); rk_rx_poll();
    expect(4,65521,SYS_CTRL,CRC_FAIL);
    assert(rk_bad_crc()==1);
    issue(4,SYS_CTRL,65521,&c,12);
    expect(4,65521,SYS_CTRL,0);
    /* The duplicate's original receive timestamp precedes completion. */
    uint32_t queued=now;
    cmd_ack_t delayed={65522,SYS_CTRL,ACK_PENDING,0};
    taskENTER_CRITICAL();
    assert(transaction_new(&ports[0],&delayed,(uint8_t*)&c,12,queued,0));
    taskEXIT_CRITICAL();
    ++now;
    complete_ack(0,65522,SYS_CTRL,BUSY,1234);
    assert(expect(4,65522,SYS_CTRL,BUSY).detail==1234);
    rk_receive(0,SYS_CTRL,65522,(uint8_t*)&c,12,queued,1);
    assert(expect(4,65522,SYS_CTRL,BUSY).detail==1234);
    unsigned a=io[4].types[CMD_ACK];
    manual_t m={0};
    issue(4,CHASSIS_MANUAL,65523,&m,16);
    traj_ctrl_t p={.action=2,.token=1};
    issue(4,TRAJ_CTRL,65524,&p,20);
    rk_tx_poll(now);
    assert(a==io[4].types[CMD_ACK]);
    arm_cmd_t stop={.cmd=ARM_STOP,.axis=0};
    issue(4,ARM_CMD,65521,&stop,44);
    expect(4,65521,ARM_CMD,0);
    assert(axis_stop_pending&1);
    axis_stop_pending=0;
    issue(4,ARM_CMD,65521,&stop,44);
    expect(4,65521,ARM_CMD,0);
    assert(axis_stop_pending&1);
    axis_stop_pending=0;
    assert(!critical_depth && !mask);
    puts("dedup: 32 records/600 ms/port, wrap, stale no admission, pending, conflict, CRC, exempt STOP x2");
}

static void tick_button(int pressed,int ms)
{
    for(int i=0;i<ms;i+=5) {
        now+=5;
        for(unsigned k=0;k<SAFETY_BEAT_COUNT;k++) safety_beat(k);
        safety_sample(now,(uint8_t)pressed);
    }
}
static void reset_test(void)
{
    uint16_t seq=65525;
    sys_cmd_t c={.cmd=2,.magic=0xa55a};
    ctl.enabled=1; ctl.twist.x=.1f; ctl.kill=0;
    issue(4,SYS_CTRL,seq,&c,12); expect(4,seq++,SYS_CTRL,BUSY);
    c.cmd=1;
    issue(4,SYS_CTRL,seq,&c,12); expect(4,seq++,SYS_CTRL,0);
    assert(safety_is_estop() && !chassis_has_command());
    failed_stops=4; faulted=1; stop_pending=1; ready=0; stopped=0;
    c=(sys_cmd_t){.cmd=2,.magic=0};
    issue(4,SYS_CTRL,seq,&c,12); expect(4,seq++,SYS_CTRL,BAD_PARAM);
    assert(safety_is_estop());
    c.magic=0xa55a;
    issue(4,SYS_CTRL,seq,&c,12); expect(4,seq++,SYS_CTRL,BUSY);
    assert(safety_is_estop() && arm_any_stop_pending());
    arm_poll(now);
    assert(safety_is_estop() && !arm_any_stop_pending());
    puts("PASS SERVICE_RESET blocked until ArmTask consumes STOP");
    issue(4,SYS_CTRL,seq,&c,12); expect(4,seq++,SYS_CTRL,0);
    assert(!safety_is_estop() && reset_pending);
    sys_cmd_t repeat={.cmd=1,.magic=0xa55a};
    issue(4,SYS_CTRL,65526,&repeat,12); expect(4,65526,SYS_CTRL,ACK_OK);
    assert(!safety_is_estop()); /* retransmission cannot relatch after service */
    repeat.magic=0;
    issue(4,SYS_CTRL,65526,&repeat,12); expect(4,65526,SYS_CTRL,CONFLICT);
    assert(!safety_is_estop());
    motor_bus_chassis_service(now);
    assert(!failed_stops && !reset_pending && group==GROUP_INIT && !ready);
    unsigned n=0;
    while(group==GROUP_INIT && n<20) { motor_bus_chassis_frame_done(HAL_OK,now++); ++n; }
    assert(ready && stopped && n==16 && !faulted);
    axis_stop_pending=0;
    tick_button(1,25); tick_button(0,40); tick_button(1,350); tick_button(0,40);
    robot_state_t s={0};
    safety_snapshot(&s);
    assert(s.pd1_seq==1 && (s.sys_flags&PD1_SHORT_EVENT));
    tick_button(1,2030);
    assert(!reset_pending);
    tick_button(1,5);
    s=(robot_state_t){0}; safety_snapshot(&s);
    assert((s.sys_flags&PD1_LONG_EVENT) && s.pd1_seq==1 && reset_pending);
    reset_pending=0;
    tick_button(1,500); tick_button(0,50);
    s=(robot_state_t){0}; safety_snapshot(&s);
    assert(s.pd1_seq==1 && !(s.sys_flags&PD1_LONG_EVENT) && !reset_pending);
    for(int duration=1995;duration<=2005;duration+=5) {
        unsigned previous=s.pd1_seq;
        tick_button(1,duration); tick_button(0,40);
        s=(robot_state_t){0}; safety_snapshot(&s);
        assert(s.pd1_seq==previous+(duration<2000));
        assert(!!reset_pending==(duration>=2000));
        assert((s.sys_flags&(PD1_SHORT_EVENT|PD1_LONG_EVENT))==
               (duration>=2000 ? PD1_LONG_EVENT:PD1_SHORT_EVENT));
        reset_pending=0;
    }
    puts("PD1 debounced release boundaries 1995/2000/2005 ms PASS");
    puts("SERVICE_RESET busy/magic/zero+failed_stops=4 -> 4x4 init FSM PASS. PD1 debounce 30 ms, 2 s long edge once");
}

#include "hx_test.h"
#include "../APP/motor_bus/motor_bus_x42s.c"
#include "e2e_test.h"
#include "patch_link.h"
#include "link62.h"
int main(void)
{
    now=100;
    rk_link_init(); ops_link_init(); system_init();
    assert(!critical_depth && !mask);
    ops_test(); tx_test(); cache_test(); reset_test(); servo_test();
    dma_test(); command_test(); cpu_test(); ops_session_test();
    owner_test(); diag_test(); mount_test();
    config62(); tray62(); idle_guard622();
    assert(!critical_depth && !mask);
    return 0;
}
