#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include <stdint.h>
#include "rk/rk_link.h"

enum {
    CHASSIS_FAULT_NONE = 0,
    CHASSIS_FAULT_MOTION_JOB = 1,
    CHASSIS_FAULT_STATUS_DISABLED = 2,
    CHASSIS_FAULT_FEEDBACK_LOST = 3,
    CHASSIS_FAULT_STOP_FAILED = 4
};

/* Initialize chassis state. ChassisTask submits drive initialization to MotorBusTask. */
void chassis_init(void);
/* Read the complete status snapshot published by the 20 ms task. */
void chassis_read_status(rk_chassis_status_t *status);
/* 请求重新使能/初始化 4 个底盘电机（由 chassisTask 执行，避免阻塞链路任务） */
void chassis_request_motor_reinit(void);
/* Stop-safe service reset: motors re-init + OPS STOP/START session restart.
 * Returns 0 when the chassis is not safely stopped or a motion is pending. */
uint8_t chassis_request_service_reset(void);
/* 调试：单轮/四轮速度测试请求，由 chassisTask 执行（链路任务不直接操作电机总线） */
void chassis_request_wheel_debug(uint8_t wheel, int16_t rpm);
void chassis_request_all_wheels_debug(int16_t rpm);

/* FreeRTOS task: consume RK3588S velocity commands and drive the four wheels. */
void chassis_task(void *argument);

/* RX/safety post a stop without mutating the running motion state. */
void chassis_post_stop(uint8_t emergency);

uint8_t chassis_is_safe_stopped(void);

/* 控制循环周期统计（ms），用于实时性诊断 */
uint16_t chassis_get_loop_period_max_ms(void);
uint16_t chassis_get_loop_period_last_ms(void);
void chassis_read_timing(uint32_t *max_us, uint32_t *misses);

/* Last latched motor fault source and per-wheel status observations. */
void chassis_get_motor_fault_diag(uint8_t *source, uint8_t *wheel, uint8_t *status_flags,
                                  uint8_t wheel_status[4], uint8_t *seen_mask,
                                  uint8_t *disabled_mask, uint8_t *special_flag_mask);

#endif /* CHASSIS_CONTROL_H */
