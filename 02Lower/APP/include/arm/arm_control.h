#ifndef R1_ARM_H
#define R1_ARM_H
#include "rk/rk_protocol.h"
enum { ARM_AXIS_Z, ARM_AXIS_X, ARM_AXIS_R };
enum { ARM_STATE_INIT, ARM_STATE_HOMING, ARM_STATE_READY, ARM_STATE_MOVING,
       ARM_STATE_FAULT, ARM_STATE_OFFLINE };
enum { ARM_FAULT_NONE, ARM_FAULT_TIMEOUT, ARM_FAULT_MOTOR, ARM_FAULT_LIMIT, ARM_FAULT_ABORTED };
enum { ARM_FLAG_HOMED=1, ARM_FLAG_MOVING=2, ARM_FLAG_ARRIVED=4, ARM_FLAG_MOTOR_OK=16 };
enum { ARM_SINGLE=1, ARM_ARCH, ARM_HOME, ARM_STOP, ARM_SET_ZERO, ARM_CLEAR, ARM_CONFIG };
enum { ARM_TRANSFER_TRAY=1, ARM_TRANSFER_FAST=2, ARM_ARCH_EARLY_DROP=4, ARM_SHORT_DROP=8, ARM_ARCH_WAIT_TRAY=16 };
enum { ARM_FAST_TRANSIT, ARM_PRECISION_DROP };
enum {
    ARM_PROFILE_BAD_PARAM=1, ARM_PROFILE_LOCK_FAIL, ARM_PROFILE_BEGIN_ERR,
    ARM_PROFILE_READY_ERR, ARM_PROFILE_MF_DISABLED, ARM_PROFILE_MF_STALL_PROT,
    ARM_PROFILE_POS_STALE, ARM_PROFILE_STATUS_STALE, ARM_PROFILE_END_ERR,
    ARM_PROFILE_FOLLOW, ARM_PROFILE_CURRENT, ARM_PROFILE_FEED
};
uint8_t arm_init(void);
void arm_task(void *argument);
void arm_poll(uint32_t now_ms);
void arm_latch_estop(void);
uint8_t arm_stop_pending(uint8_t axis);
uint8_t arm_any_stop_pending(void);
uint8_t arm_is_busy(void);
uint8_t arm_chassis_permitted(void);
uint8_t arm_wire_tray_permitted(void);
uint8_t arm_refresh_wheels(void);
uint8_t arm_tray_interlock_ok(void);
void arm_travel_x_feedback(int32_t raw);
uint8_t arm_dispatch(const arm_cmd_t *cmd);
void arm_snapshot(robot_state_t *state,diag_t *diag);
#endif
