/* Exercise the actual SafetyTask loop, including the no-scheduler FE fallback.
 * Register doubles do not model a physical drive or its holding torque. */
#include <assert.h>
#include <stdio.h>
#include <setjmp.h>
#include <string.h>
#include "main.h"
#include "cmsis_os.h"
#define SYSTEM_TIMING_H
static uint32_t system_wait_period(uint32_t *next,uint32_t period);
static uint32_t now, mask, stop_calls, hold_calls, latch_calls, end_at, moving, offline, missed;
static uint32_t halted, feeds, skipped, test_kind;
static jmp_buf env;
static struct { volatile uint32_t APB1ENR, AHB1ENR, CSR; } clocks;
static struct { volatile uint32_t KR,PR,RLR; } wdg;
static struct { volatile uint32_t CR1,CR3,BRR,SR,DR; } u;
static struct { volatile uint32_t NDTR; } dma;
static uint8_t wire[80];
static unsigned bytes;
#define RCC (&clocks)
#define IWDG (&wdg)
#define USART3 (&u)
#define DMA1_Stream3 (&dma)
#define RCC_APB1ENR_USART3EN 1U
#define RCC_AHB1ENR_DMA1EN 2U
#define RCC_CSR_LSION 1U
#define RCC_CSR_LSIRDY 2U
#define USART_CR3_DMAT 128U
#define USART_CR1_UE 1U
#define USART_CR1_TE 2U
#define USART_SR_TXE 128U
#define USART_SR_TC 64U
#define PANIC_TEST_TX(b) do { assert(bytes<sizeof(wire));wire[bytes++]=(b); } while(0)
static volatile struct { uint32_t CYCCNT; } dwt;
#define __NOP() do {dwt.CYCCNT+=360U;} while(0)
#define __DSB() ((void)0)
#define DWT (&dwt)
#include "../APP/include/system/panic_stop.h"
#include "../APP/safety/safety_monitor.c"

uint32_t HAL_GetTick(void) {return now;}
uint32_t __get_PRIMASK(void) {return mask;}
void __disable_irq(void) {mask=1;}
void __set_PRIMASK(uint32_t x) {mask=x;}
test_gpio_t test_gpio_a={.IDR=2};
uint8_t rk_online(uint32_t ms) { (void)ms; return test_kind!=7; }
uint8_t chassis_has_command(void) { return moving && !safety_is_estop(); }
uint8_t motor_bus_chassis_fault(void) { return 0; }
void motor_bus_chassis_request_reinit(void) {}
uint8_t servo_online(void) { return 1; }
uint8_t arm_is_busy(void) { return test_kind==7; }
uint8_t arm_any_stop_pending(void) { return 0; }
void arm_latch_estop(void) {assert(!mask);++latch_calls; motor_bus_z_hold();}
void motor_bus_z_hold(void){assert(!mask);++hold_calls;}
void chassis_post_stop(void){assert(!mask);++stop_calls;}
uint8_t motor_bus_chassis_moving(void) {return moving;}
uint8_t motor_bus_chassis_ready(void) {return 1;}
uint8_t motor_bus_x42s_get_rpm(uint8_t id,int16_t *rpm,uint32_t *stamp)
{
    assert(id<=4U && id);
    *rpm=10;
    *stamp=now-(offline==id ? 301U:20U);
    return 1U;
}
void motor_bus_x42s_get_stats(motor_bus_x42s_stats_t *s) {memset(s,0,sizeof(*s));}
void servo_get_status(uint8_t *online,uint8_t *err) {*online=1; (void)err;}
void fault_capture(uint32_t code)
{
    halted=code;
    __disable_irq();
    assert(panic_stop_motors()==0xfe);
    longjmp(env,1);
}
static uint32_t system_wait_period(uint32_t *next,uint32_t period)
{
    assert(!mask && period==5);
    if (wdg.KR==0xAAAAU) ++feeds;
    else ++skipped;
    wdg.KR=0;
    now+=period;
    (*next)+=period;
    for(unsigned id=0;id<SAFETY_BEAT_COUNT;id++) if (id!=missed) safety_beat(id);
    if (test_kind==1 && now==5) {
        safety_request_estop(0);
        safety_request_estop(0);
    }
    if (now==end_at) longjmp(env,1);
    return 0;
}
static void scenario(unsigned id,unsigned wheels,unsigned stale,unsigned beat,unsigned ms)
{
    test_kind=id;
    now=mask=stop_calls=hold_calls=latch_calls=feeds=skipped=halted=0U;
    end_at=ms;
    moving=wheels;offline=stale;missed=beat;
    safety_init();
    if (!setjmp(env)) safety_task(NULL);
    assert(wdg.PR==4 && wdg.RLR==2000);
    assert(stop_calls==hold_calls && latch_calls==hold_calls);
    assert(hold_calls<=1);
}
int main(void)
{
    clocks.CSR=RCC_CSR_LSIRDY;
    assert(panic_stop_motors()==0U && !bytes);
    clocks.APB1ENR=1;clocks.AHB1ENR=2;
    u.BRR=88;u.CR1=3;u.CR3=USART_CR3_DMAT;dma.NDTR=2;
    assert(panic_stop_motors()==0U && u.CR3==0 && !bytes);
    u.SR=USART_SR_TXE|USART_SR_TC;dma.NDTR=0;
    scenario(1,0,3,99,10000);
    assert(safety_is_estop() && hold_calls==1 && !skipped && feeds==2000);
    assert(!halted && !safety.streak);
    (void)safety_service_reset();
    assert(!safety_is_estop());
    scenario(2,0,3,99,5000);
    assert(!hold_calls && !skipped && !safety.streak);
    scenario(3,1,3,99,300);
    assert(!safety_is_estop());
    scenario(4,1,3,99,310);
    assert(safety_is_estop() && hold_calls==1 && !skipped);
    assert(safety.streak==0 && (faults&SAFETY_FLAG_MOTOR_FAULT));
    scenario(5,1,0,SAFETY_BEAT_ARM,805);
    (void)safety_service_reset();
    assert(safety_is_estop() && hold_calls==1 && skipped==1 && safety.streak==3);
    assert(!halted && (faults&SAFETY_FLAG_BEAT_MISS));
    scenario(6,1,0,SAFETY_BEAT_MOTOR_BUS,1000);
    assert(halted==0x105U && mask && bytes==40U && now==800U);
    for(unsigned j=0;j<bytes;j+=5) {
        if (j==0 || j==35) assert(wire[j]==5);
        assert(wire[j+1]==0xfe && wire[j+2]==0x98 && !wire[j+3] && wire[j+4]==0x6b);
    }
    scenario(7,0,0,99,250);
    assert((faults&SAFETY_FLAG_LINK_LOST) && hold_calls==1);
    puts("PASS latched software stop 10 s/2000 watchdog feeds, wheel loss 300 ms, heartbeat x3");
    puts("PASS dead owner terminal path, stuck DMA/TC bounded return, Z-first FE x8, no F3");
    return 0;
}
