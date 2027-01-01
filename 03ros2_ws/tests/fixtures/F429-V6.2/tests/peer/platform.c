/* F103 physical inputs, flash and serial substituted by in-memory endpoints.
 * Keep the actual session, control, encoder geometry solver and link queues. */
#include "ops9_session.h"
#include "ops9_control.h"
#include "ops_link.h"
#include "app_config.h"
#include "calibration.h"
#include "usart.h"
#include <string.h>
#include <assert.h>
static unsigned lock;
static const uint8_t *from_f429,*to_f429;
static unsigned incoming,outgoing;
#ifndef OPS_HOST
void Encoder_init(void) {}
void Encoder_reset_accum(void) {}
uint8_t Encoder_idle(void) { return 1; }
void Encoder_sample(wheel_sample_t *q) { *q=(wheel_sample_t){.quiet=1}; }
void IMU_init(void) {}
void IMU_cal_begin(uint32_t now) { (void)now; assert(0); }
const IMU_para_t *IMU_tick(uint32_t now,uint8_t quiet)
{
    static IMU_para_t sample;
    assert(quiet);
    sample=(IMU_para_t){.last_update_tick=now,.gyro_tick=now,.frame_valid=1,.gyro_valid=1,
        .fresh=1,.zupt=1,.rate_available=1,.heading_gap_ms=10,
        .gyro_z_dps=-.02f,.gyro_z_bias_dps=-.02f,.b_53=.015f*OPS9_RAD_PER_DEG};
    return &sample;
}
uint8_t Cal_load(ops9_cal_t *cal)
{
    *cal=(ops9_cal_t){{1,1},{OPS9_ENCODER0_ALPHA_RAD,OPS9_ENCODER1_ALPHA_RAD},0,0};
    return 1;
}
uint8_t Cal_store(const ops9_cal_t *cal) { (void)cal; assert(0); return 0; }
uint8_t Cal_valid(const ops9_cal_t *cal) { (void)cal; return 0; }
#else
#include "tim.h"
peer_timer_t peer_timers[2];
struct peer_gpio peer_io;
unsigned peer_primask,peer_cal_writes;
static uint8_t sensor[22],pages[2][CAL_PAGE_SIZE];
static unsigned sensor_n,flash_open;
uint8_t *host_flash_page(uint32_t addr)
{
    assert(addr==CAL_PAGE_A || addr==CAL_PAGE_B);
    return pages[addr==CAL_PAGE_B];
}
int HAL_FLASH_Unlock(void) { assert(!flash_open); flash_open=1; return 0; }
int HAL_FLASH_Lock(void) { assert(flash_open); flash_open=0; return 0; }
int HAL_FLASHEx_Erase(const FLASH_EraseInitTypeDef *page,uint32_t *err)
{
    assert(flash_open && page->TypeErase==FLASH_TYPEERASE_PAGES && page->NbPages==1);
    memset(host_flash_page(page->PageAddress),0xff,CAL_PAGE_SIZE);
    *err=0; return 0;
}
int HAL_FLASH_Program(uint32_t kind,uint32_t addr,uint16_t half)
{
    assert(flash_open && kind==FLASH_TYPEPROGRAM_HALFWORD && !(addr&1U));
    uint8_t *p=host_flash_page(addr&~1023U)+(addr&1023U);
    assert(p[0]==255 && p[1]==255);
    memcpy(p,&half,2); return 0;
}
void peer_pulses(unsigned wheel,int steps)
{
    assert(wheel<2 && steps>-65536 && steps<65536);
    peer_timer_t *t=peer_timers+wheel;
    uint16_t dir=(uint16_t)(1U<<wheel);
    if(steps && ((steps>0)!=!!(peer_io.IDR&dir))) {
        peer_io.IDR^=dir;
        Encoder_dir_edge((uint8_t)wheel,t->CNT,steps>0);
    }
    t->CNT=(uint16_t)(t->CNT+(steps<0?-steps:steps));
}
void peer_imu(int16_t gyro,int16_t angle)
{
    assert(!sensor_n);
    for(unsigned j=0;j<2;j++) {
        uint16_t code=(uint16_t)(j?angle:gyro);
        uint8_t *p=sensor+11*j;
        memset(p,0,11);
        p[0]=0x55; p[1]=(uint8_t)(0x52+j);
        p[6]=(uint8_t)code; p[7]=(uint8_t)(code>>8);
        for(unsigned i=0;i<10;i++) p[10]=(uint8_t)(p[10]+p[i]);
    }
    sensor_n=22;
}
#endif
uint32_t Serial_lock(void) { return lock++; }
void Serial_unlock(uint32_t old) { assert(lock==old+1); lock=old; }
void Serial_reset_rx(serial_port_t port)
{
#ifdef OPS_HOST
    if(port==SENSOR) { sensor_n=0; return; }
#endif
    assert(port==LINK); incoming=0;
}
void Serial_tx_watchdog(serial_port_t port,uint32_t now) { (void)now; assert(port==LINK || port==SENSOR); }
int Serial_take(serial_port_t port,uint8_t *dst)
{
#ifdef OPS_HOST
    if(port==SENSOR) {
        int n=(int)sensor_n; memcpy(dst,sensor,sensor_n); sensor_n=0; return n;
    }
#endif
    assert(port==LINK && incoming<=OPS9_LINK_DMA_SIZE);
    int n=(int)incoming;
    if(n) memcpy(dst,from_f429,incoming);
    incoming=0;
    return n;
}
void Serial_tx_start(serial_port_t port,const uint8_t *data,uint16_t n)
{
#ifdef OPS_HOST
    if(port==SENSOR) {
        assert(n==5 && data[0]==0xff && data[1]==0xaa);
        ++peer_cal_writes; IMU_tx_complete(1); return;
    }
#endif
    assert(port==LINK && outgoing==0 && n<=42);
    to_f429=data; outgoing=n;
}

void peer_start(void)
{
#ifdef OPS_HOST
    sensor_n=peer_primask=peer_cal_writes=flash_open=0;
    memset(pages,0xff,sizeof pages);
    memset(peer_timers,0,sizeof peer_timers);
    peer_io=(struct peer_gpio){.IDR=3};
#endif
    incoming=outgoing=lock=0;
    Ops9_init();
}

unsigned peer_step(uint32_t ms,const uint8_t *cmd,unsigned n,uint8_t *wire)
{
    from_f429=cmd;
    incoming=n;
    Ops9_tick(ms);
    unsigned used=0;
    while(outgoing) {
        assert(outgoing+used<=128);
        memcpy(wire+used,to_f429,outgoing);
        used+=outgoing;
        outgoing=0;
        Link_tx_complete(1);
    }
    assert(!lock && !incoming && Link_free()==4);
    return used;
}
