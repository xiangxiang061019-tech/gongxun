#ifndef TEST_TASK_H
#define TEST_TASK_H

#include "FreeRTOS.h"
#include <stdint.h>
#ifdef TEST_CHECK_LOCKS
extern int critical_depth;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() (--critical_depth)
#else
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#endif
typedef void *TaskHandle_t;
static inline UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t) { (void)t; return 240; }
typedef struct { const char *pcTaskName; uint32_t usStackHighWaterMark; } TaskStatus_t;
static inline UBaseType_t uxTaskGetSystemState(TaskStatus_t *tasks, UBaseType_t count, uint32_t *total)
{ (void)tasks; (void)count; (void)total; return 0U; }

#endif
