#ifndef MOTOR_BUS_CHASSIS_H
#define MOTOR_BUS_CHASSIS_H

#include <stdint.h>

#include "motor_bus/motor_bus_x42s.h"

/* ChassisTask publishes one desired four-wheel speed vector.  MotorBusTask
 * consumes it at a fixed cadence; commands do not create jobs or ACK chains. */
void motor_bus_chassis_init(void);
void motor_bus_chassis_set_velocity(const int16_t rpm_x10[4]);
void motor_bus_chassis_stop(void);
void motor_bus_chassis_request_reinit(void);

uint8_t motor_bus_chassis_ready(void);
uint8_t motor_bus_chassis_stopped(void);
uint8_t motor_bus_chassis_fault(void);

/* Called only by MotorBusTask. Returns 1 when this call used the bus. */
uint8_t motor_bus_chassis_service(uint32_t now_ms);

HAL_StatusTypeDef motor_bus_x42s_chassis_stop(uint8_t address);

/* RK stop path compatibility. */
void motor_bus_cancel_move(void);

#endif
