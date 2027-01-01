#ifndef R1_PROTOCOL_H
#define R1_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#include <float.h>

/* Both targets are little endian IEEE-754. Never cast a DMA pointer. */
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error R1 wire structs require a little endian target
#endif
#define R1_VERSION 2U
#define R1_SCHEMA 0x0202U
#define R1_MAX 96U
#define R1_WIRE (R1_MAX+10U)
enum { OPS_POSE=1, OPS_ACK=2, OPS_CMD=0x10 };
enum { CHASSIS_MANUAL=0x10, TRAJ_UPLOAD, TRAJ_CTRL, ARM_CMD=0x20, SERVO_CMD,
       OPS_CTRL=0x30, SYS_CTRL, CMD_ACK=0x80, ROBOT_STATE, DIAG_SNAPSHOT };
enum { ACK_OK, BAD_PARAM, BUSY, UNHOMED, Z_LOW, BAD_STATE, QUEUE_FULL,
       CRC_FAIL, OPS_FAULT, CONFLICT, ACK_PENDING=255 };
enum { R1_LINK=1, R1_EN=2, R1_ESTOP=4, R1_STOPPED=8, R1_MOTORS=16,
       R1_OPS=32, R1_ZUPT=64, R1_GYRO=128, R1_FUSED=256, R1_SLIP=512,
       R1_CBF=1024, R1_ARCH=2048, R1_PREC=4096, PD1_SHORT_EVENT=8192,
       PD1_LONG_EVENT=16384, R1_FAULT=32768 };
#pragma pack(push,1)
typedef struct {
    uint32_t tick_ms;
    uint16_t epoch_id, flags;
    int32_t x_cmm,y_cmm,yaw_mdeg;
    int16_t gz_cdps,b53_mdps,b52_mdps;
    uint16_t imu_age_ms;
} ops_pose_t;
typedef struct {
    uint16_t req_seq;
    uint8_t cmd,status;
    uint16_t epoch_id,flags;
    float cal[6];
} ops_ack_t;
typedef struct { uint8_t cmd,subflags; uint16_t res; uint8_t arg[24]; } ops_cmd_t;
typedef struct { uint16_t req_seq; uint8_t req_type,code; int32_t detail; } cmd_ack_t;
typedef struct {
    uint32_t tick_ms;
    uint16_t sys_flags,ops_epoch_id,ops_age_ms,ops_seq;
    int32_t x_cmm,y_cmm,yaw_mdeg;
    int16_t vx_mms,vy_mms,wz_cdps,nullspace_res_mms,wheel_rpm_x10[4];
    uint8_t wheel_fault_mask,pd1_seq;
    int32_t pos[3];
    uint8_t stat[3],fault[3];
    uint16_t grip_pos;
    uint8_t grip_flags,grip_load_pct;
    uint16_t tray_pos;
    uint8_t tray_flags,tray_age_10ms;
    uint32_t token;
    uint8_t state,err,seg_idx,seg_count;
    uint32_t progress_cmm;
    int16_t cte_cmm,yaw_err_cdeg,cbf_min_h_cmm;
    uint8_t limit_flags,safety_fault_code;
    uint16_t scale_x_x10000,scale_y_x10000,z_current_ma,proto_schema;
} robot_state_t;
typedef struct {
    uint32_t uptime_ms;
    int16_t ops_b53_mdps,ops_b52_mdps;
    uint16_t ops_flags,ops_rx_drops,z_max_cmm,x_max_cmm,r_safe_z_cmm,z_cruise_cmm;
    uint16_t grip_closed_raw,grip_open_raw,rls_kx,rls_ky,rls_kw;
    int16_t rls_cwx;
    uint16_t bus3_peak_us,bus3_tx_fails,chassis_max_us,ekf_max_us;
    uint32_t free_heap_bytes;
    uint8_t task_stacks[8];
    uint32_t rk_rx_bad_crc,rk_tx_drops_uart4,fw_build_id;
    uint16_t r_backlash_cdeg,x_backlash_cmm;
} diag_t;
typedef struct { int32_t vx_mms,vy_mms,wz_cdps; uint8_t flags,res; uint16_t ttl_ms; } manual_t;
typedef struct {
    uint8_t sub,count;
    uint16_t flags;
    uint32_t token,timeout_ms;
    float tx,ty,angle,x_sign,y_sign,yaw_sign,yaw_offset,ox,oy,max_v,max_w;
} traj_begin_t;
typedef struct {
    uint8_t sub,idx,flags,res;
    uint32_t token;
    float ax,ay,a_yaw,tax,tay,bx,by,b_yaw,tbx,tby,sweep,length,v_init,v_peak,v_final,a_max;
    float ta_yaw,tb_yaw;
    uint16_t left,right,margin,gamma;
} traj_seg_t;
typedef struct { uint8_t sub,res; uint16_t crc; uint32_t token; } traj_commit_t;
typedef struct {
    uint8_t action,mode;
    uint16_t timeout_ms;
    uint32_t token;
    int16_t dx,dy,dyaw;
    uint16_t vmax,wmax,res;
} traj_ctrl_t;
typedef struct {
    uint8_t cmd,axis,flags,res;
    uint16_t gate,cruise,r_win,x_win,margin;
    int32_t target[3];
    uint16_t rate[3][2],tray_pos,tray_spd,res2;
} arm_cmd_t;
typedef struct { uint8_t cmd,id; uint16_t flags,pos,spd,torque,res[3]; } servo_cmd_t;
typedef struct { uint8_t cmd,arg; uint16_t magic; int32_t val0,val1; } sys_cmd_t;
#pragma pack(pop)

#define WIRE_SIZE(type,n) _Static_assert(sizeof(type)==(n),#type " wire length")
_Static_assert(sizeof(float)==4 && FLT_MANT_DIG==24,"float32");
WIRE_SIZE(ops_pose_t,28); WIRE_SIZE(ops_ack_t,32); WIRE_SIZE(ops_cmd_t,28);
WIRE_SIZE(cmd_ack_t,8); WIRE_SIZE(robot_state_t,96); WIRE_SIZE(diag_t,68);
WIRE_SIZE(manual_t,16); WIRE_SIZE(traj_begin_t,56); WIRE_SIZE(traj_seg_t,88);
WIRE_SIZE(traj_commit_t,8); WIRE_SIZE(traj_ctrl_t,20); WIRE_SIZE(arm_cmd_t,44);
WIRE_SIZE(servo_cmd_t,16); WIRE_SIZE(sys_cmd_t,12);
_Static_assert(offsetof(robot_state_t,fault)==57 && offsetof(robot_state_t,token)==68 &&
               offsetof(robot_state_t,proto_schema)==94 && offsetof(diag_t,fw_build_id)==60 &&
               offsetof(diag_t,r_backlash_cdeg)==64 && offsetof(diag_t,x_backlash_cmm)==66 &&
               offsetof(traj_seg_t,ta_yaw)==72 && offsetof(traj_seg_t,tb_yaw)==76 &&
               offsetof(traj_seg_t,left)==80 && R1_MAX==96 && R1_WIRE==106,"offsets");

typedef struct { uint8_t bytes[R1_WIRE],used; uint32_t last_ms,bad_crc,bad_len; } parser_t;
typedef void (*r1_handler_t)(unsigned port,uint8_t type,uint16_t seq,const uint8_t *p,
                             uint16_t n,uint32_t ms,uint8_t good);
uint16_t r1_crc(uint16_t crc,const void *payload,size_t n);
uint16_t r1_encode(uint8_t *dst,uint8_t type,uint16_t seq,const void *payload,uint16_t n);
void r1_feed(parser_t *s,unsigned port,uint8_t b,uint32_t ms,r1_handler_t receive);
static inline uint16_t sat16(uint32_t n) { return n>65535U ? 65535U:(uint16_t)n; }
#endif
