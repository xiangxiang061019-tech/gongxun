#ifndef F429_PANIC_STOP_H
#define F429_PANIC_STOP_H
#include "main.h"
#include "config/config_app.h"
#include "motor_bus/motor_bus_frames.h"

/* Terminal exceptions only, after PRIMASK=1. Never return to live DMA code.
 * The normal stop path remains under the USART3 owner's control. Neither
 * HAL tick nor an IRQ can be relied upon here. Hard loop bounds also cover
 * a stopped DWT or unavailable line clock. */
static inline void panic_delay(uint32_t microseconds)
{
    uint32_t cycles=microseconds*180U;
    uint32_t from=DWT->CYCCNT;
    for (uint32_t n=0;n<cycles && DWT->CYCCNT-from<cycles;n++) __NOP();
}

static inline uint8_t panic_ready(uint32_t flag)
{
    for (uint32_t n=0;n<18000U;n++) if (USART3->SR&flag) return 1U;
    return 0U;
}

static inline uint32_t panic_stop_motors(void)
{
    static const uint8_t order[]={
        ARM_Z_MOTOR_ADDR,ARM_R_MOTOR_ADDR,ARM_X_MOTOR_ADDR,
        CHASSIS_MOTOR_ADDR_0,CHASSIS_MOTOR_ADDR_1,CHASSIS_MOTOR_ADDR_2,
        CHASSIS_MOTOR_ADDR_3,ARM_Z_MOTOR_ADDR
    };
    if (!(RCC->APB1ENR&RCC_APB1ENR_USART3EN) || !USART3->BRR ||
        (USART3->CR1&(USART_CR1_UE|USART_CR1_TE))!=(USART_CR1_UE|USART_CR1_TE)) return 0U;
    /* Let a valid in-flight frame finish. Stop DMA requests before taking
     * ownership. No half-written preload may be followed by a SYNC. */
    if (USART3->CR3&USART_CR3_DMAT) {
        if (RCC->AHB1ENR&RCC_AHB1ENR_DMA1EN) {
            for (uint32_t n=0;n<72000U && DMA1_Stream3->NDTR;n++) __NOP();
        }
        USART3->CR3&=~USART_CR3_DMAT;
        __DSB();
    }
    (void)panic_ready(USART_SR_TC);
    panic_delay(MOTOR_BUS_SYNC_GUARD_US);
    uint32_t emitted=0;
    for (unsigned k=0;k<sizeof(order);k++) {
        uint8_t frame[X42S_STOP_SIZE];
        motor_bus_stop_frame(frame,order[k],X42S_EXECUTE_NOW);
        for (unsigned j=0;j<sizeof(frame);j++) {
            if (!panic_ready(USART_SR_TXE)) return emitted;
#ifdef PANIC_TEST_TX
            PANIC_TEST_TX(frame[j]);
#else
            USART3->DR=frame[j];
#endif
        }
        if (!panic_ready(USART_SR_TC)) return emitted;
        emitted|=1UL<<order[k];
        panic_delay(2000U);
    }
    return emitted; /* local TC only, not confirmation of torque */
}
#endif
