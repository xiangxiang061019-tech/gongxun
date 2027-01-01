#ifndef OPS_LINK_H
#define OPS_LINK_H
#include "rk/rk_protocol.h"
typedef struct {
    ops_pose_t pose;
    uint32_t rx_ms;
    uint16_t seq,scale_id;
    float sx,sy,yaw_offset_rad; /* internal snapshot, never serialized */
} ops_sample_t;
void ops_link_init(void);
void ops_mount_from_begin(const traj_begin_t *head);
void ops_link_poll(void);
void ops_link_rx_event(uint16_t end);
void ops_link_uart_error(void);
void ops_link_tx_complete(void);
void ops_link_tx_aborted(void);
void ops_link_rx_aborted(void);
uint8_t ops_request(const ops_cmd_t *cmd,unsigned port,uint16_t seq,uint8_t stationary);
void ops_receive(unsigned port,uint8_t type,uint16_t seq,const uint8_t *p,uint16_t n,uint32_t ms,uint8_t good);
uint8_t ops_take(ops_sample_t *sample);
void ops_committed(const ops_sample_t *sample);
uint8_t ops_referencing(void);
uint16_t ops_drops(void);
#endif
