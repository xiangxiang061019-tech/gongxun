#ifndef TEST_TASK_H
#define TEST_TASK_H

#include "FreeRTOS.h"
#include <stdint.h>
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
typedef struct { const char *pcTaskName; uint32_t usStackHighWaterMark; } TaskStatus_t;
static inline UBaseType_t uxTaskGetSystemState(TaskStatus_t *tasks, UBaseType_t count, uint32_t *total)
{ (void)tasks; (void)count; (void)total; return 0U; }

#endif
