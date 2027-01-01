#ifndef MOTOR_BUS_CHASSIS_H
#define MOTOR_BUS_CHASSIS_H

#include <stdint.h>

#include "motor_bus/motor_bus_x42s.h"

/* ChassisTask publishes one desired four-wheel speed vector.  MotorBusTask
 * consumes it at a fixed cadence; commands do not create jobs or ACK chains. */
void motor_bus_chassis_init(void);
void motor_bus_chassis_set_velocity(const int16_t rpm_x10[4]);
/* Last fully transmitted group, not encoder feedback or pending preloads. */
void motor_bus_chassis_sent(int16_t rpm_x10[4]);
void motor_bus_chassis_stop(void);
void motor_bus_chassis_request_reinit(void);

uint8_t motor_bus_chassis_ready(void);
uint8_t motor_bus_chassis_stopped(void);
/* Inhibit arm profiles from the first wheel request through stop completion.
 * An uninitialized drive with no velocity request is idle for arm bench use. */
uint8_t motor_bus_chassis_moving(void);
/* A received stop ACK alone cannot release the X extension interlock. */
uint8_t motor_bus_chassis_settling(void);
void motor_bus_chassis_observe_rpm(uint8_t wheel_index, uint16_t magnitude, uint32_t now);
uint8_t motor_bus_chassis_fault(void);
uint8_t motor_bus_chassis_initializing(void);
uint8_t motor_bus_chassis_group_active(void);

/* Called by MotorBusTask while the UART is idle. Returns 1 only if this
 * service visit claimed a frame. A quiet wheel yields the bus. */
uint8_t motor_bus_chassis_service(uint32_t now_ms);
void motor_bus_chassis_frame_done(HAL_StatusTypeDef result, uint32_t now_ms);
void motor_bus_chassis_transport_fault(void);


#endif
