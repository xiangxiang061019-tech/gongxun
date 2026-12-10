#ifndef TEST_FREERTOS_H
#define TEST_FREERTOS_H

#include <stddef.h>
typedef unsigned int UBaseType_t;
static inline size_t xPortGetFreeHeapSize(void) { return 0U; }
static inline size_t xPortGetMinimumEverFreeHeapSize(void) { return 0U; }

#endif
