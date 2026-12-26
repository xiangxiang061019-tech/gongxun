#ifndef RK_LINK_H
#define RK_LINK_H

#include <stdint.h>

#include "nav/nav_track.h"
#include "nav/segment_route.h"

/* UART4 is the competition controller; USART1 is the PC debug port. */
enum {
    RK_LINK_SOURCE_PRIMARY = 0,
    RK_LINK_SOURCE_DEBUG = 1,
    RK_LINK_SOURCE_COUNT = 2
};

/* Velocity mode for manual, visual and conventional OPS motion. */
typedef struct {
    int32_t vx_mm_s, vy_mm_s, yaw_mdeg_s;
    uint32_t stream_generation;
    uint16_t sequence;
    uint8_t enabled, emergency_stop;
} rk_velocity_command_t;

/* 上报给上位机的底盘状态 */
typedef struct
{
    uint32_t uptime_ms;     /* 下位机运行时间，ms */
    int16_t wheel_rpm[4];   /* 四轮目标/已下发 RPM（顺序 FL/FR/RR/RL） */
    int16_t actual_rpm_x10[4]; /* X firmware feedback, signed 0.1 RPM */
    uint16_t actual_valid_mask; /* bit i = actual_rpm_x10[i] is valid */
    uint16_t flags;         /* RK_STATUS_FLAG_* 位组合 */
    int32_t x_mm;
    int32_t y_mm;
    uint8_t nav_state;
    uint8_t safety_flags;   /* 安全标志（SAFETY_FLAG_*，bit6=轮速反馈丢失） */
    uint8_t ops_flags;      /* bit0 valid, bit1 session ready */
    int32_t yaw_mdeg;       /* 当前航向（0.001°，来自 OPS） */
    int16_t nav_heading_cdeg; /* 导航目标航向（0.01°） */
    int16_t nav_yaw_err_cdeg; /* 导航航向误差（0.01°） */
    int32_t wheel_x_mm;      /* 轮式里程计 X（调试） */
    int32_t wheel_y_mm;      /* 轮式里程计 Y */
    int32_t wheel_yaw_mdeg;  /* 轮式积分航向（0.001°） */
    uint16_t odom_flags;     /* bit0 融合初始化 bit1 OPS校正 bit2 轮式缺数据 */
    int16_t odom_corr_mm_x10;/* 本周期 OPS 与轮式预测差（0.1mm） */
    int16_t odom_dbg_wheel0_mm;
    int16_t odom_dbg_wheel1_mm;
    int16_t odom_dbg_wheel2_mm;
    int16_t odom_dbg_wheel3_mm;
    int16_t odom_dbg_vx_mm;
    int16_t odom_dbg_vy_mm;
    int16_t odom_dbg_dyaw_cdeg;
    nav_snapshot_t route;
    route_report_t segments;
} rk_chassis_status_t;

/* 链路统计（诊断用，部分字段随状态帧上报） */
typedef struct
{
    uint32_t valid_frames;      /* 校验通过的有效帧数 */
    uint32_t bad_frames;        /* CRC/版本错误或类型/长度非法的帧数 */
    uint32_t missing_frames;    /* 由序号差推断的丢失帧数 */
    uint32_t duplicate_frames;  /* 重复序号帧数 */
    uint32_t stale_frames;      /* 序号倒退（过期）帧数 */
    uint32_t rx_overruns;       /* 环形缓冲写满导致的丢字节次数 */
    uint32_t uart_errors;       /* UART4 + USART1 硬件错误总数（ORE/FE 等） */
    uint32_t tx_errors;         /* 状态帧发送失败次数 */
} rk_link_stats_t;

/* 初始化链路状态并启动 UART4、USART1 循环 DMA 接收。 */
void rk_link_init(void);

/* Process the current receive buffer in RkRxTask. */
void rk_link_poll(void);
/* ChassisTask owns navigation; RX only validates frames and queues messages. */
void rk_link_service_nav(uint8_t stationary, uint8_t allow_start, uint32_t now);
void rk_link_set_nav_active(uint8_t active);
void rk_link_service_segments(uint8_t stationary, uint8_t allowed);
uint8_t rk_link_segments_current(void);
void rk_link_set_chassis_motion_allowed(uint8_t allowed);
uint8_t rk_link_get_command(rk_velocity_command_t *command, uint32_t now_ms);
/* A stop or a new motion invalidates the lease, even if a heartbeat follows it. */
uint8_t rk_link_command_current(uint32_t generation);

void rk_rx_task(void *argument);

/* 拷贝一份链路统计（留给调试/诊断接口用） */
void rk_link_get_stats(rk_link_stats_t *stats);
uint16_t rk_rx_last_sequence(void);
void rk_rx_sequence_snapshot(uint16_t *primary, uint16_t *debug);
void rk_rx_owner_snapshot(uint8_t *motion_source, uint8_t *nav_source);
uint8_t rk_rx_dma_flags(void);

/* 由 UART4 的 DMA 半满、满和 IDLE 回调触发。 */
void rk_link_uart_rx_event(uint16_t size);
void rk_link_uart_error(void);       /* 串口错误：置恢复标志，由 poll 兜底恢复 */
void rk_link_debug_uart_rx_event(uint16_t size);
void rk_link_debug_uart_error(void);
void rk_link_rx_aborted(uint8_t source);

#endif /* RK_LINK_H */
