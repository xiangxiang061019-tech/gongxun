#include "system/system_init.h"
#include "system/system_tasks.h"
#include "main.h"
#include "config/config_app.h"
#include "arm/arm_control.h"
#include "chassis/chassis_control.h"
#include "motor_bus/motor_bus_x42s.h"
#include "rk/rk_link.h"
#include "rk/rk_tx.h"
#include "safety/safety_monitor.h"

static void system_startup_failed(void)
{
    rk_tx_report_startup_failure();
    /* The scheduler cannot start. Allow the fault report to leave DMA before
     * resetting. This path only runs before any motor is enabled. */
    uint32_t started = HAL_GetTick();
    while (rk_tx_startup_failure_pending() &&
           (uint32_t)(HAL_GetTick() - started) < 20U) {
        __WFI();
    }
    Error_Handler();
}

void system_init(void)
{
    chassis_init();
    safety_init();
    if (!rk_tx_init() || !arm_init() || motor_bus_x42s_transport_init() != HAL_OK)
        system_startup_failed();
#if RK_BOOT_STATUS_ENABLE
    rk_chassis_status_t boot = {.uptime_ms = HAL_GetTick()};
    rk_link_send_status(&boot);
#endif
    if (!system_tasks_create()) system_startup_failed();
}
