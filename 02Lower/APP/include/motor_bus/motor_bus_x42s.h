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
    uint8_t flags, command_pending, failed, bad_flags, cancelled;
} motor_bus_z_feedback_t;
HAL_StatusTypeDef motor_bus_z_begin(void);
void motor_bus_z_feedback(motor_bus_z_feedback_t *out);
uint8_t motor_bus_z_cancel(void);
HAL_StatusTypeDef motor_bus_z_end(uint8_t abort_motion);
HAL_StatusTypeDef motor_bus_z_backoff_absolute(int32_t target, uint16_t rpm_x10);

/* Reserved only during R absolute moves. One outstanding command, with
 * acknowledged completion, cancellation and an independent velocity lease. */
HAL_StatusTypeDef motor_bus_arm_begin(uint8_t addr);
HAL_StatusTypeDef motor_bus_arm_ready(uint8_t addr);
/* Start with position, then alternate on the millisecond BusTask clock. */
void motor_bus_arm_poll_start(uint8_t addr, uint8_t period_ms, uint8_t invalidate);
void motor_bus_arm_recheck_status(uint8_t addr);
HAL_StatusTypeDef motor_bus_r_feed(int16_t rpm_x10, uint16_t ramp);
/* Retire only a positively acknowledged terminal F6(0). Keep the lease. */
HAL_StatusTypeDef motor_bus_r_confirm_zero(void);
uint8_t motor_bus_arm_cancel(uint8_t addr);
HAL_StatusTypeDef motor_bus_arm_end(uint8_t addr, uint8_t abort_motion);
HAL_StatusTypeDef motor_bus_arm_lock(uint8_t addr, int32_t angle_tenths, uint16_t rpm_x10, uint16_t ramp);

HAL_StatusTypeDef motor_bus_r_begin(void);
HAL_StatusTypeDef motor_bus_r_ready(void);
HAL_StatusTypeDef motor_bus_r_lock(int32_t angle_tenths, uint16_t rpm_x10, uint16_t ramp);
uint8_t motor_bus_r_cancel(void);
HAL_StatusTypeDef motor_bus_r_end(uint8_t abort_motion);

/* The following command APIs return HAL_OK when queued. The dedicated bus task
 * starts DMA and handles completion/ACK deadlines without waiting in callers.
 * Their callers must not access huart3 TX directly. */
HAL_StatusTypeDef motor_bus_x42s_set_ctrl_mode(uint8_t address, uint8_t mode, uint8_t save_to_flash);
HAL_StatusTypeDef motor_bus_x42s_enable(uint8_t address, uint8_t enable, uint8_t synchronized);
HAL_StatusTypeDef motor_bus_x42s_set_velocity(uint8_t address, int16_t rpm, uint16_t acceleration, uint8_t synchronized);
HAL_StatusTypeDef motor_bus_x42s_set_velocity_x10(uint8_t address, int16_t rpm_x10,
                                                  uint16_t acceleration, uint8_t synchronized);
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

/* X firmware S_VEL feedback. Values are signed 0.1 RPM units. The validity
 * mask has one bit per chassis motor address/order. */
void motor_bus_x42s_get_actual_rpm_x10(int16_t rpm_x10[4], uint16_t *valid_mask);
/* 单个地址的最新 0x35 实测转速（0.1RPM）与时间戳；返回 0 表示无数据 */
uint8_t motor_bus_x42s_get_rpm(uint8_t address, int16_t *rpm_x10, uint32_t *stamp_ms);

/* 查询链路诊断：已发查询数、超时数、待发位置掩码、位置有效掩码、离线掩码 */
void motor_bus_x42s_get_query_debug(uint16_t *sent, uint16_t *timeouts,
                            uint16_t *pending_pos, uint8_t *pos_valid_mask,
                            uint8_t *offline_mask);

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

/* 位置清零命令（0x0A 0x6D），排队发送、不阻塞；ack 计数在收到回复时自增，
 * 调用方对比前后计数即可确认驱动器已执行。 */
HAL_StatusTypeDef motor_bus_x42s_clear_position(uint8_t address);
/* 解除堵转/过热/过流保护（0x0E 0x52）。驱动器屏幕报 Clogging Protect! 时调用。 */
HAL_StatusTypeDef motor_bus_x42s_clear_protection(uint8_t address);
uint8_t motor_bus_x42s_get_clear_seq(uint8_t address, uint8_t *seq);
uint8_t motor_bus_x42s_get_clear_status(uint8_t address, uint8_t *status);

typedef struct {
    uint32_t tx_completed;
    uint32_t tx_failed;
    uint32_t queue_full;
    uint32_t stale_motion;
    uint32_t optional_ack_misses;
    uint32_t pending;
    uint8_t faulted;
    uint8_t motion_blocked;
} motor_bus_x42s_stats_t;
void motor_bus_x42s_get_stats(motor_bus_x42s_stats_t *stats);
/* Chassis-only motion block mask, independent of arm addresses. */
uint8_t motor_bus_x42s_chassis_motion_blocked(void);

/* 诊断：成功发出的位置帧/清零命令计数 */
void motor_bus_x42s_get_tx_counters(uint16_t *fd_sent, uint16_t *clear_sent);
/* 诊断：查询到回帧的最大延迟（微秒），用于设定 MOTOR_BUS_REPLY_TIMEOUT_MS */
uint32_t motor_bus_x42s_get_reply_latency_max_us(void);
/* 发送队列剩余空间（诊断用） */
uint16_t motor_bus_x42s_get_tx_queue_space(void);
#endif
