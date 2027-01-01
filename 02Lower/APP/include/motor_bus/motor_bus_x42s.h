#ifndef MOTOR_BUS_X42S_H
#define MOTOR_BUS_X42S_H

#include <stdint.h>
#include "main.h"

HAL_StatusTypeDef motor_bus_x42s_transport_init(void);
/* system_tasks.c creates the sole USART3 motor bus task. */
void motor_bus_x42s_task(void *argument);
void motor_bus_x42s_uart_tx_complete(void);
void motor_bus_x42s_uart_error(void);
void motor_bus_x42s_uart_rx_error(void);
void motor_bus_x42s_uart_rx_glitch(void);
void motor_bus_x42s_uart_tx_aborted(void);
void motor_bus_x42s_uart_rx_aborted(void);
void motor_bus_x42s_rx_event(void);
void motor_bus_x42s_wake_task(void);

/* Private to Z HOME. Only one USART3 owner. A sample is published only
 * after matching 3A, 36 and 35 replies from one post-command poll. */
typedef struct {
    uint32_t sample, sampled_ms, command_ms;
    int32_t position, latest_pos;
    uint32_t pos_seq, sample_pos_seq;
    uint16_t rpm_abs_x10, phase_ma;
    uint8_t flags, command_pending, failed, bad_flags, cancelled, stale;
} motor_bus_z_feedback_t;
HAL_StatusTypeDef motor_bus_z_begin(void);
void motor_bus_z_feedback(motor_bus_z_feedback_t *out);
uint8_t motor_bus_z_cancel(void);
HAL_StatusTypeDef motor_bus_z_end(uint8_t abort_motion);
HAL_StatusTypeDef motor_bus_z_backoff_absolute(int32_t target, uint16_t rpm_x10);

/* Reserved during supervised axis moves. One outstanding command, with
 * acknowledged completion, cancellation and an independent velocity lease. */
HAL_StatusTypeDef motor_bus_arm_begin(uint8_t addr);
void motor_bus_arm_clear(uint8_t addr);
void motor_bus_z_hold(void);
void motor_bus_z_renew(void);
void motor_bus_rotation_floor(int32_t zero, int32_t pitch_cmm, int32_t height_cmm);
HAL_StatusTypeDef motor_bus_arm_feed(uint8_t addr, int16_t rpm_x10, uint16_t ramp);
uint8_t motor_bus_arm_phase(uint8_t addr, uint16_t *ma, uint32_t *age);
void motor_bus_arm_monitor_current(uint8_t addr, uint8_t enable);
HAL_StatusTypeDef motor_bus_arm_ready(uint8_t addr);
/* Start with position, then alternate on the millisecond BusTask clock. */
void motor_bus_arch_schedule(uint8_t enable);
void motor_bus_arm_poll_start(uint8_t addr, uint8_t period_ms, uint8_t invalidate);
void motor_bus_arm_recheck_status(uint8_t addr);
/* Low bits 1=matched positive, 2=failed. High bits are a generation. */
uint32_t motor_bus_init_ack(uint8_t addr,uint8_t enable);
uint32_t motor_bus_peak_us(void);
void motor_bus_arm_cancel(uint8_t addr, uint8_t stop_unowned);
HAL_StatusTypeDef motor_bus_arm_end(uint8_t addr, uint8_t abort_motion);
HAL_StatusTypeDef motor_bus_arm_lock(uint8_t addr, int32_t angle_tenths, uint16_t rpm_x10, uint16_t ramp);

/* The following command APIs return HAL_OK when queued. The dedicated bus task
 * starts DMA and handles completion/ACK deadlines without waiting in callers.
 * Their callers must not access huart3 TX directly. */
HAL_StatusTypeDef motor_bus_x42s_set_mode(uint8_t address, uint8_t ctrl_mode, uint8_t save);
HAL_StatusTypeDef motor_bus_x42s_set_pid(uint8_t address, uint8_t save,
                                         uint32_t ptkp, uint32_t pbkp,
                                         uint32_t vkp, uint32_t vki);
HAL_StatusTypeDef motor_bus_x42s_set_stiffness(uint8_t address, uint8_t save,
                                               uint32_t stiffness);
HAL_StatusTypeDef motor_bus_x42s_enable(uint8_t address, uint8_t enable, uint8_t synchronized);
HAL_StatusTypeDef motor_bus_x42s_set_velocity(uint8_t address, int16_t rpm, uint16_t acceleration, uint8_t synchronized);
HAL_StatusTypeDef motor_bus_x42s_set_velocity_clim(uint8_t address, int16_t rpm, uint16_t acceleration, uint16_t max_ma, uint8_t synchronized);
/* Official X_V2 FD trajectory-position command. angle_tenths is signed 0.1°. */
HAL_StatusTypeDef motor_bus_x42s_set_position(uint8_t address, int32_t angle_tenths,
                                      uint16_t rpm, uint16_t acceleration,
                                      uint16_t deceleration, uint8_t reference,
                                      uint8_t synchronized);
HAL_StatusTypeDef motor_bus_x42s_stop(uint8_t address, uint8_t synchronized);
HAL_StatusTypeDef motor_bus_x42s_set_homing_params(uint8_t address, uint8_t save,
                                                   uint8_t mode, uint8_t dir,
                                                   uint16_t vel_rpm, uint32_t timeout_ms,
                                                   uint16_t stall_vel_rpm, uint16_t stall_ma,
                                                   uint16_t stall_ms, uint8_t power_on_home);
HAL_StatusTypeDef motor_bus_x42s_start_homing(uint8_t address, uint8_t mode, uint8_t synchronized);
HAL_StatusTypeDef motor_bus_x42s_abort_homing(uint8_t address);
/* MotorBusTask submits one chassis frame at a time. Result arrives through
 * motor_bus_chassis_frame_done. The guard runs immediately before DMA starts. */
typedef uint8_t (*motor_bus_x42s_start_guard_t)(void);
uint8_t motor_bus_x42s_start_chassis(const uint8_t *frame, uint16_t length,
                                    uint8_t require_ack,
                                    motor_bus_x42s_start_guard_t guard);

uint8_t motor_bus_x42s_get_rpm(uint8_t address, int16_t *rpm_x10, uint32_t *stamp_ms);

/* ============ 异步读取（不阻塞调用方） ============
 * 请求只置位，真正的查询和解析都在 X42S 总线任务里完成，结果写入按地址的
 * 缓存。chassis / arm 任务只读缓存，不再直接占用 USART3，也不会把控制周期
 * 拖长。age_ms 返回该数据距今多久，调用方据此判断新鲜度。 */
HAL_StatusTypeDef motor_bus_x42s_request_position(uint8_t address);
HAL_StatusTypeDef motor_bus_x42s_request_status(uint8_t address);
HAL_StatusTypeDef motor_bus_x42s_request_homing_status(uint8_t address);
uint8_t motor_bus_x42s_get_position(uint8_t address, int32_t *tenths, uint32_t *age_ms);
uint8_t motor_bus_x42s_get_status_flags(uint8_t address, uint8_t *flags, uint32_t *age_ms);
uint8_t motor_bus_x42s_get_homing_status(uint8_t address, uint8_t *flags, uint32_t *age_ms);
/* 把缓存标记为无效：之后只有“新收到的回复”才算数，避免用上一动作的旧数据
 * 做判据（例如上一帧的到位标志被误当成这一次的）。 */
void motor_bus_x42s_invalidate_position(uint8_t address);
void motor_bus_x42s_invalidate_status(uint8_t address);
void motor_bus_x42s_invalidate_homing_status(uint8_t address);

/* Z zeroing is verified by the homing owner. */
HAL_StatusTypeDef motor_bus_x42s_clear_position(uint8_t address);
/* 解除堵转/过热/过流保护（0x0E 0x52）。驱动器屏幕报 Clogging Protect! 时调用。 */
HAL_StatusTypeDef motor_bus_x42s_clear_protection(uint8_t address);

typedef struct {
    uint32_t tx_failed;
    uint32_t optional_ack_misses;
    uint8_t faulted;
    uint8_t motion_blocked;
} motor_bus_x42s_stats_t;
void motor_bus_x42s_get_stats(motor_bus_x42s_stats_t *stats);
#endif
