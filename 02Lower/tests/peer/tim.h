/* Substitutes for the two F103 external counters and their direction GPIOs. */
#ifndef PEER_TIM_H
#define PEER_TIM_H
#include "usart.h"
#include <assert.h>
typedef struct { uint16_t CNT; } peer_timer_t;
extern peer_timer_t peer_timers[2];
extern struct peer_gpio { uint16_t IDR,PR; } peer_io;
#define TIM1 (peer_timers+0)
#define TIM2 (peer_timers+1)
#define htim1 peer_timers[0]
#define htim2 peer_timers[1]
#define GPIOA (&peer_io)
#define EXTI (&peer_io)
#define DIRT1_Pin 1U
#define DIRT1A11_Pin 2U
static inline int HAL_TIM_Base_Start(peer_timer_t *t) { (void)t; return HAL_OK; }
#define Error_Handler() assert(0)
extern unsigned peer_primask;
#define __get_PRIMASK() peer_primask
#define __disable_irq() (peer_primask=1)
#define __set_PRIMASK(v) (peer_primask=(v))
#endif
