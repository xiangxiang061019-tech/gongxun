#ifndef R1_CHASSIS_H
#define R1_CHASSIS_H
#include "rk/rk_protocol.h"
void chassis_init(void);
void chassis_task(void *argument);
void chassis_poll(uint32_t now);
void chassis_post_stop(void);
uint8_t chassis_has_command(void);
uint8_t chassis_stationary(void);
uint8_t chassis_ops_stationary(uint8_t cmd);
uint8_t chassis_manual(const manual_t *c,uint32_t stamp);
uint8_t chassis_upload(const uint8_t *p,uint16_t n,unsigned port);
uint8_t chassis_action(const traj_ctrl_t *c,unsigned port,uint32_t stamp);
uint8_t chassis_debug(const sys_cmd_t *c,uint32_t stamp);
uint8_t chassis_rls_reset(void);
void chassis_snapshot(robot_state_t *s,diag_t *diag);
#endif
