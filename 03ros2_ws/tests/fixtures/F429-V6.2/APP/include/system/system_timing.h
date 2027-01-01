#ifndef SYSTEM_TIMING_H
#define SYSTEM_TIMING_H

#include "cmsis_os.h"

/* Absolute release time. Skip missed releases without drifting off phase. */
static inline uint32_t system_wait_period(uint32_t *next, uint32_t period_ms)
{
    uint32_t period_ticks = (period_ms * osKernelGetTickFreq() + 999U) / 1000U;
    *next += period_ticks;
    int32_t late = (int32_t)(osKernelGetTickCount() - *next);
    uint32_t missed = late >= 0 ? (uint32_t)late / period_ticks + 1U : 0U;
    *next += missed * period_ticks;
    (void)osDelayUntil(*next);
    return missed;
}

#endif
