#ifndef OPS_LINK_H
#define OPS_LINK_H

#include <stdint.h>

typedef struct
{
    float x_mm;
    float y_mm;
    float yaw_deg;
    float yaw_rate_dps;
    uint32_t sequence;
    uint32_t generation;
    uint32_t last_pose_ms;
    uint32_t yaw_rate_ms;
    uint8_t valid;
    uint8_t ready;
    uint8_t yaw_rate_valid;
    /* Same unscaled samples as the text stream used by r1_base. */
    float raw_x_mm, raw_y_mm;
} ops_pose_t;

/* Call init once after USART2 + its circular RX/normal TX DMA are configured.
 * Only poll owns parsing/session state; call it from one task every 1 ms. */
void ops_link_init(void);
void ops_link_poll(void);
/* Restart the OPS STOP/START session from the OPS task context.
 * X/Y origin is reset; the HWT101 yaw reference is retained. */
void ops_link_request_reset(void);
/* Forward USART2 HAL callbacks here. ISR paths never parse or transmit. */
void ops_link_rx_event(uint16_t size);
void ops_link_uart_error(void);
void ops_link_tx_complete(void);
void ops_link_tx_aborted(void);
void ops_link_rx_aborted(void);
/* Safe task-to-task copy. now is re-sampled under PRIMASK to avoid a caller's
 * older tick preceding a newer snapshot. valid requires pose + RUNNING/IMU=1 STATUS freshness.
 * Display coordinates default to X=OPS raw Y, Y=OPS raw X. Yaw stays raw. */
void ops_link_get_pose(ops_pose_t *pose, uint32_t now);
/* 运行时设置 OPS 距离比例（真实距离/OPS读数），范围 0.5~2.0 */
void ops_link_set_position_scale(float scale);

/* ---- 经 UART4 的 OPS 透传（上位机不再直连 OPS 串口） ----
 * take_line : 取出一条 OPS 原文（不含 CR/LF），供 OPS 任务交给 RK 发送任务。
 *             返回 1 = 取到一行，0 = 队列空。 */
uint8_t ops_link_take_line(char *out, uint8_t capacity);
/* queue_command : PC 下发的 0x04 透传命令入队（不含 CR/LF，函数自动补），
 *                 由 service_tx 在空闲时发出。返回 1 = 已入队，0 = 队列满/非法。 */
uint8_t ops_link_queue_command(const char *text, uint8_t length);

#endif
