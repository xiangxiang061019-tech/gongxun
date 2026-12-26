#ifndef MOTOR_BUS_CHASSIS_H
#define MOTOR_BUS_CHASSIS_H

#include <stdint.h>

#include "motor_bus/motor_bus_x42s.h"

/* ChassisTask publishes one desired four-wheel speed vector.  MotorBusTask
 * consumes it at a fixed cadence; commands do not create jobs or ACK chains. */
void motor_bus_chassis_init(void);
void motor_bus_chassis_set_velocity(const int16_t rpm_x10[4]);
/* Moving autonomous straight. Manual, debug and stops use the original API. */
void motor_bus_chassis_set_travel(const int16_t rpm_x10[4]);
/* Last fully transmitted group, not encoder feedback or pending preloads. */
void motor_bus_chassis_sent(int16_t rpm_x10[4]);
void motor_bus_chassis_stop(void);
void motor_bus_chassis_request_reinit(void);

uint8_t motor_bus_chassis_ready(void);
uint8_t motor_bus_chassis_stopped(void);
/* Inhibit arm profiles from the first wheel request through stop completion.
 * An uninitialized drive with no velocity request is idle for arm bench use. */
uint8_t motor_bus_chassis_moving(void);
uint8_t motor_bus_chassis_fault(void);

/* Called by MotorBusTask while the UART is idle. Returns 1 while a chassis
 * sequence reserves the bus, even when it is waiting for an interframe gap. */
uint8_t motor_bus_chassis_service(uint32_t now_ms);
void motor_bus_chassis_frame_done(HAL_StatusTypeDef result, uint32_t now_ms);
void motor_bus_chassis_transport_fault(void);

/* RK stop path compatibility. */
void motor_bus_cancel_move(void);

#endif
