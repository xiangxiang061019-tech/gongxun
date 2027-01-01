#include "safety/safety_monitor.h"
#include "config/config_app.h"
#include "main.h"
#include "chassis/chassis_control.h"
#include "motor_bus/motor_bus_chassis.h"
#include "servo/servo_bus.h"
#include "system/system_timing.h"
#include "system/fault_capture.h"
#include "arm/arm_control.h"
#include "rk/rk_link.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

static volatile uint32_t beats[SAFETY_BEAT_COUNT];
static volatile uint8_t faults;
static struct {
    uint32_t edge,down,event,last_check,wheel_start;
    uint8_t raw,stable,held,seq,streak,tracking;
    uint16_t code;
} safety;

void safety_init(void)
{
    memset(&safety,0,sizeof(safety));
    safety.last_check=HAL_GetTick();
    for(unsigned i=0;i<SAFETY_BEAT_COUNT;i++) beats[i]=safety.last_check;
    faults=0;
}

void safety_beat(uint8_t id) { if(id<SAFETY_BEAT_COUNT) beats[id]=HAL_GetTick(); }
uint8_t safety_is_estop(void) { return (faults&SAFETY_FLAG_ESTOP)!=0; }

void safety_request_estop(uint8_t reason)
{
    taskENTER_CRITICAL();
    uint8_t first=!safety_is_estop();
    faults|=SAFETY_FLAG_ESTOP|reason;
    if(first) {
        chassis_post_stop();
        arm_latch_estop(); /* revoke mailboxes and request Z FE immediately */
    }
    taskEXIT_CRITICAL();
}

/* Stop evidence may be precisely what a failed bus cannot supply. Require
 * zero authority instead. FE precedes enable in every reinitialization. */
uint8_t safety_service_reset(void)
{
    uint8_t rc=ACK_OK;
    taskENTER_CRITICAL();
    if(arm_any_stop_pending() || chassis_has_command() || (arm_is_busy() && !safety_is_estop())) rc=BUSY;
    else if(faults&SAFETY_FLAG_BEAT_MISS) rc=BAD_STATE;
    else {
        chassis_post_stop();
        motor_bus_chassis_request_reinit();
        faults&=SAFETY_FLAG_SERVO_OFF;
        safety.tracking=0;
    }
    taskEXIT_CRITICAL();
    return rc;
}

static void button(uint32_t now,uint8_t pressed)
{
    if(pressed!=safety.raw) { safety.edge=now; safety.raw=pressed; }
    /* When a debounced release and the 2 s threshold share a sample,
     * >= 2 s takes priority. A held button cannot repeat the reset. */
    if(safety.stable && !safety.held && now-safety.down>=START_BUTTON_LONG_MS) {
        safety.held=1;
        safety.code=PD1_LONG_EVENT;
        safety.event=now;
        (void)safety_service_reset();
    }
    if(pressed!=safety.stable && now-safety.edge>=START_BUTTON_DEBOUNCE_MS) {
        safety.stable=pressed;
        if(pressed) { safety.down=now; safety.held=0; }
        else if(!safety.held) {
            ++safety.seq;
            safety.code=PD1_SHORT_EVENT;
            safety.event=now;
        }
    }
}

static void feedback(uint32_t now)
{
    static const uint8_t ids[]={CHASSIS_MOTOR_ADDR_0,CHASSIS_MOTOR_ADDR_1,
        CHASSIS_MOTOR_ADDR_2,CHASSIS_MOTOR_ADDR_3};
    if(!motor_bus_chassis_ready() || !motor_bus_chassis_moving() || safety_is_estop()) {
        safety.tracking=0;
        return;
    }
    if(!safety.tracking) { safety.tracking=1; safety.wheel_start=now; }
    if(now-safety.wheel_start<SAFETY_MOTOR_FEEDBACK_TIMEOUT_MS) return;
    for(unsigned i=0;i<4;i++) {
        uint32_t stamp;
        int16_t rpm;
        if(!motor_bus_x42s_get_rpm(ids[i],&rpm,&stamp) || now-stamp>SAFETY_MOTOR_FEEDBACK_TIMEOUT_MS) {
            safety_request_estop(SAFETY_FLAG_MOTOR_FAULT);
            return;
        }
    }
}

void safety_sample(uint32_t now,uint8_t pressed)
{
    button(now,pressed);
    feedback(now);
    if(!safety_is_estop() && (arm_is_busy() || chassis_has_command()) && !rk_online(now))
        safety_request_estop(SAFETY_FLAG_LINK_LOST);
    if(now-safety.last_check<SAFETY_CHECK_MS) return;
    safety.last_check=now;
    uint8_t missing=0;
    for(unsigned i=0;i<SAFETY_BEAT_COUNT;i++)
        if(now-beats[i]>SAFETY_BEAT_TIMEOUT_MS) missing=1;
    if(!missing) safety.streak=0;
    else if(safety.streak<SAFETY_BEAT_CONFIRM_CHECKS) ++safety.streak;
    if(safety.streak>=SAFETY_BEAT_CONFIRM_CHECKS) {
        safety_request_estop(SAFETY_FLAG_BEAT_MISS);
        /* A dead bus task cannot execute the FE mailbox. */
        if(now-beats[SAFETY_BEAT_MOTOR_BUS]>SAFETY_BEAT_TIMEOUT_MS) fault_capture(0x105);
    }
    motor_bus_x42s_stats_t stats;
    motor_bus_x42s_get_stats(&stats);
    if(stats.faulted || stats.motion_blocked || motor_bus_chassis_fault()) {
        faults|=SAFETY_FLAG_MOTOR_FAULT;
        if(chassis_has_command() || arm_is_busy()) safety_request_estop(SAFETY_FLAG_MOTOR_FAULT);
    } else if(!safety_is_estop()) faults&=(uint8_t)~SAFETY_FLAG_MOTOR_FAULT;
    if(servo_online()) faults&=(uint8_t)~SAFETY_FLAG_SERVO_OFF;
    else faults|=SAFETY_FLAG_SERVO_OFF;
}

void safety_snapshot(robot_state_t *s)
{
    taskENTER_CRITICAL();
    if(safety_is_estop()) s->sys_flags|=R1_ESTOP;
    if(faults) s->sys_flags|=R1_FAULT;
    s->safety_fault_code=faults;
    s->pd1_seq=safety.seq;
    if(HAL_GetTick()-safety.event<100) s->sys_flags|=safety.code;
    taskEXIT_CRITICAL();
}

void safety_task(void *argument)
{
    (void)argument;
    uint32_t next=osKernelGetTickCount();
#if SAFETY_IWDG_ENABLE
    RCC->CSR|=RCC_CSR_LSION;
    uint32_t start=HAL_GetTick();
    while(!(RCC->CSR&RCC_CSR_LSIRDY)) if(HAL_GetTick()-start>=100) fault_capture(0x106);
    IWDG->KR=0x5555U;
    IWDG->PR=4;
    IWDG->RLR=2000;
    IWDG->KR=0xCCCCU;
#endif
    for(;;) {
        safety_sample(HAL_GetTick(),(START_BUTTON_PORT->IDR&START_BUTTON_PIN)==0);
#if SAFETY_IWDG_ENABLE
        if(!(faults&SAFETY_FLAG_BEAT_MISS)) IWDG->KR=0xAAAAU;
#endif
        system_wait_period(&next,5);
    }
}
