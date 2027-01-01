#include "system/system_init.h"
#include "system/system_tasks.h"
#include "main.h"
#include "arm/arm_control.h"
#include "chassis/chassis_control.h"
#include "motor_bus/motor_bus_x42s.h"
#include "rk/rk_tx.h"
#include "safety/safety_monitor.h"
#include "servo/servo_bus.h"

void system_init(void)
{
    chassis_init();
    safety_init();
    rk_tx_init();
    servo_init();
    if(!arm_init() || motor_bus_x42s_transport_init()!=HAL_OK || !system_tasks_create())
        Error_Handler();
}
