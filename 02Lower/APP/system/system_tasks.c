#include "system/system_tasks.h"
#include "system/system_timing.h"
#include "arm/arm_control.h"
#include "chassis/chassis_control.h"
#include "config/config_app.h"
#include "motor_bus/motor_bus_x42s.h"
#include "ops/ops_link.h"
#include "rk/rk_link.h"
#include "rk/rk_tx.h"
#include "rk/rk_protocol.h"
#include "safety/safety_monitor.h"
#include "servo/servo_bus.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define OPS_TASK_PERIOD_MS 5U

static void ops_task(void *argument)
{
    (void)argument;
    uint32_t next = osKernelGetTickCount();
    for (;;) {
        safety_beat(SAFETY_BEAT_OPS);
        ops_link_poll();
        for (unsigned i = 0; i < 6U; ++i) {
            char line[RK_OPS_TEXT_MAX + 1U];
            if (!ops_link_take_line(line, sizeof(line))) break;
            rk_link_send_ops_text(line, (uint8_t)strlen(line));
        }
        system_wait_period(&next, OPS_TASK_PERIOD_MS);
    }
}

typedef struct {
    osThreadFunc_t entry;
    osThreadAttr_t attributes;
    uint8_t diag_slot;
} system_task_t;

static const system_task_t tasks[] = {
    {safety_task,         {.name = "SafetyTask",   .stack_size = 1024U, .priority = osPriorityRealtime},     0U},
    {chassis_task,        {.name = "ChassisTask",  .stack_size = 4096U, .priority = osPriorityHigh},         2U},
    {ops_task,            {.name = "OpsTask",      .stack_size = 2048U, .priority = osPriorityAboveNormal2}, 7U},
    {rk_rx_task,          {.name = "RkRxTask",     .stack_size = 1024U, .priority = osPriorityAboveNormal1}, 4U},
    {motor_bus_x42s_task, {.name = "MotorBusTask", .stack_size = 1536U, .priority = osPriorityAboveNormal},  1U},
    {arm_task,            {.name = "ArmTask",      .stack_size = 1024U, .priority = osPriorityNormal},       3U},
    {rk_tx_task,          {.name = "RkTxTask",     .stack_size = 1536U, .priority = osPriorityBelowNormal},  6U},
#if SERVO_ENABLE
    {servo_task,          {.name = "ServoTask",    .stack_size =  768U, .priority = osPriorityBelowNormal},  5U},
#endif
};
static osThreadId_t task_handles[sizeof(tasks) / sizeof(tasks[0])];

uint8_t system_tasks_create(void)
{
    for (unsigned i = 0; i < sizeof(tasks) / sizeof(tasks[0]); ++i) {
        task_handles[i] = osThreadNew(tasks[i].entry, NULL, &tasks[i].attributes);
        if (task_handles[i] == NULL) return 0U;
    }
    return 1U;
}

void system_tasks_read_stack_space(uint8_t free_words[8])
{
    memset(free_words, 0, 8U);
    for (unsigned i = 0; i < sizeof(tasks) / sizeof(tasks[0]); ++i) {
        if (task_handles[i] == NULL) continue;
        UBaseType_t words = uxTaskGetStackHighWaterMark((TaskHandle_t)task_handles[i]);
        free_words[tasks[i].diag_slot] = (uint8_t)(words > UINT8_MAX ? UINT8_MAX : words);
    }
}
