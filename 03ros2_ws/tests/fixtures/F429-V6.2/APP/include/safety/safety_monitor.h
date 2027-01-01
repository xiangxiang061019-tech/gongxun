#ifndef R1_SAFETY_H
#define R1_SAFETY_H
#include "rk/rk_protocol.h"
enum {
    SAFETY_BEAT_CHASSIS, SAFETY_BEAT_ARM, SAFETY_BEAT_SERVO, SAFETY_BEAT_OPS,
    SAFETY_BEAT_MOTOR_BUS, SAFETY_BEAT_RKTX, SAFETY_BEAT_RKRX, SAFETY_BEAT_COUNT
};
enum { SAFETY_FLAG_BEAT_MISS=1, SAFETY_FLAG_MOTOR_FAULT=4,
       SAFETY_FLAG_SERVO_OFF=8, SAFETY_FLAG_ESTOP=16, SAFETY_FLAG_LINK_LOST=32 };
void safety_init(void);
void safety_task(void *argument);
void safety_beat(uint8_t id);
void safety_request_estop(uint8_t reason);
uint8_t safety_is_estop(void);
uint8_t safety_service_reset(void);
void safety_sample(uint32_t now,uint8_t pressed);
void safety_snapshot(robot_state_t *s);
#endif
