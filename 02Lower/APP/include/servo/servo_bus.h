#ifndef R1_SERVO_H
#define R1_SERVO_H
#include "rk/rk_protocol.h"
uint8_t servo_grasp_ok(void);
uint8_t servo_empty_confirmed(void);
uint8_t servo_tray_ready(uint16_t target_pos);
uint8_t servo_tray_claim(uint16_t pos);
uint8_t servo_tray_start(uint16_t pos,uint16_t speed);
void servo_tray_release(void);
uint8_t servo_set_aux_position(uint8_t id,uint16_t pos,uint16_t speed,uint16_t ms);
uint8_t servo_dispatch(const servo_cmd_t *cmd);
void servo_snapshot(robot_state_t *s,diag_t *d);
uint8_t servo_online(void);
void servo_task(void *argument);
void servo_init(void);
void servo_poll(uint32_t now);
void servo_tx_complete(void);
void servo_tx_error(void);
void servo_rx_error(void);
void servo_tx_aborted(void);
void servo_rx_aborted(void);
void servo_rx_chunk(uint16_t end);
#endif
