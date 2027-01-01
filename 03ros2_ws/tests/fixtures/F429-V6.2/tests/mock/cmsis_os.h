#ifndef TEST_CMSIS_OS_H
#define TEST_CMSIS_OS_H

#include <stdint.h>
typedef void *osMessageQueueId_t;
typedef void *osThreadId_t;
typedef enum { osPriorityBelowNormal=16, osPriorityNormal=24, osPriorityAboveNormal1=33,
    osPriorityAboveNormal2=34, osPriorityAboveNormal4=36, osPriorityHigh=40, osPriorityRealtime=48 } osPriority_t;
typedef void (*osThreadFunc_t)(void *);
typedef struct { const char *name; uint32_t stack_size; osPriority_t priority; } osThreadAttr_t;
enum { osOK, osError, osFlagsWaitAny, osKernelRunning };
static inline int osKernelGetState(void) { return osKernelRunning; }
static inline uint32_t osKernelGetTickCount(void) { return 0U; }
static inline uint32_t osKernelGetTickFreq(void) { return 1000U; }
static inline int osDelayUntil(uint32_t tick) { (void)tick; return osOK; }
#ifdef TEST_POSITION_BUS_DELAY
int osDelay(uint32_t tick);
#else
static inline int osDelay(uint32_t tick) { (void)tick; return osOK; }
#endif

static inline osThreadId_t osThreadNew(void (*fn)(void *), void *arg, const osThreadAttr_t *attr)
{ (void)fn; (void)arg; (void)attr; return (void *)1; }
static inline osThreadId_t osThreadGetId(void) { return (void *)1; }
static inline uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t flags) { (void)id; return flags; }
static inline uint32_t osThreadFlagsClear(uint32_t flags) { return flags; }
#define osFlagsError 0x80000000U
#define osFlagsErrorTimeout 0xFFFFFFFEU
static inline uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout)
{ (void)options; (void)timeout; return flags; }
#if defined(TEST_RK_DMA_QUEUE) || defined(TEST_BUS_DMA)
osMessageQueueId_t osMessageQueueNew(uint32_t count, uint32_t size, const void *attr);
uint32_t osMessageQueueGetSpace(osMessageQueueId_t id);
uint32_t osMessageQueueGetCount(osMessageQueueId_t id);
int osMessageQueueReset(osMessageQueueId_t id);
int osMessageQueueGet(osMessageQueueId_t id, void *item, uint8_t *priority, uint32_t timeout);
#else
static inline osMessageQueueId_t osMessageQueueNew(uint32_t count, uint32_t size, const void *attr)
{ (void)count; (void)size; (void)attr; return (void *)1; }
static inline uint32_t osMessageQueueGetSpace(osMessageQueueId_t id) { (void)id; return 8U; }
static inline uint32_t osMessageQueueGetCount(osMessageQueueId_t id) { (void)id; return 0U; }
static inline int osMessageQueueGet(osMessageQueueId_t id, void *item, uint8_t *priority, uint32_t timeout)
{ (void)id; (void)item; (void)priority; (void)timeout; return osError; }
static inline int osMessageQueueReset(osMessageQueueId_t id) { (void)id; return osOK; }
#endif
int osMessageQueuePut(osMessageQueueId_t id, const void *item, uint8_t priority, uint32_t timeout);

#endif
