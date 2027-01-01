#ifndef ARM_INTERNAL_H
#define ARM_INTERNAL_H
#include "arm/arm_control.h"
#include "arm_stream.h"
#include "servo/servo_bus.h"
#include "safety/safety_monitor.h"
#include "motor_bus/motor_bus_chassis.h"
#include "chassis/chassis_control.h"
#include "system/system_timing.h"
#include <math.h>
#include <string.h>

#define ARM_TENTHS_PER_REV 3600.0f
#define ARM_ZERO_WAIT_MS 800U
#define ARM_ZERO_TOL_TENTHS 30
#define FD_POLL_MS 10U
#define FD_FRESH_MS 120U
#define FD_STALE_MS 800U
enum { FD_IDLE, FD_START, FD_ACK, FD_WAIT, AXIS_STREAM };
enum { ARCH_OFF, ARCH_RISE, ARCH_CRUISE, ARCH_GUARDED, ARCH_LAND };
typedef struct {
    uint8_t addr;
    int8_t dir_sign,home_dir_sign;
    float min_mm,speed_mm_s,accel_mm_s2;
} arm_axis_cfg_t;
typedef struct {
    uint8_t state,fault,flags,homed,init_stage,move_issued,homing_stage,col_seen_busy;
    uint8_t profile_fault_detail,profile_fault_mf,short_drop,home_detail;
    uint8_t init_retry_detail,col_origin_valid;
    int32_t col_origin;
    int32_t command_c,trim_c; /* nominal and signed physical take-up, hundredths */
    int32_t pos_tenths,zero_raw;
    float pos_mm,target_mm,move_speed_mm_s,move_accel_mm_s2;
    uint32_t next_pos_ms,next_arrive_ms,deadline_ms,stage_ms,ack_generation,col_poll_ms;
} arm_axis_rt_t;
typedef struct {
    uint8_t phase,owned,still,bad_status,mf,arrived_seen,has_start,relock_count;
    uint16_t last_stream_rpm_x10;
    uint32_t bad_status_ms,arrived_ms,settle_ms,verified_ms,relock_ms;
    int32_t verified;
    float goal;
    uint32_t begin_ms,sample_ms,since_ms;
    int32_t low,high,mark_raw;
    uint8_t marked;
    int8_t move_dir;
} arm_profile_t;
typedef struct {
    uint8_t flags;
    uint16_t z_gate_cmm,z_cruise_cmm,z_drop_r_window_cdeg,z_drop_x_window_cmm,z_vertical_margin_cmm;
    int32_t target[3];
    uint16_t speed[3],accel[3],tray_pos,tray_speed;
} arm_lift_cmd_t;
typedef struct {
    arm_lift_cmd_t cmd;
    uint8_t arch_phase,origin_valid,active,launched,mode;
    int32_t guard_cmm,rise_origin,x_goal_c;
    arm_scurve_t tail;
    float clear,gate,duration;
    uint32_t start,finish;
} arch_t;

extern arm_axis_rt_t g[3];
extern const arm_axis_cfg_t g_cfg[3];
extern const float g_mpr[3];
extern float g_r_safe_z_mm,g_max_mm[3],g_r_backlash_deg,g_x_backlash_mm;
extern int8_t last_dir[3];
void arm_reset_direction(uint8_t axis);
uint8_t arm_physical_goal(uint8_t axis,int32_t command,int32_t raw,int32_t *offset);
uint8_t arm_preview_goal(uint8_t axis,int32_t command,int32_t *physical);
uint8_t arm_x_travel_goal(int32_t command,int32_t physical);
uint8_t arm_travel_active(void);
extern volatile uint8_t r_precision,axis_stop_pending;
extern arch_t lift;
extern axis_stream_t axis_stream[3];
extern arm_profile_t profiles[3];
int32_t arm_mm_to_tenths(uint8_t axis,float mm);
float arm_tenths_to_mm(uint8_t axis,int32_t tenths);
uint8_t z_encoder_at_height(int32_t raw,int32_t cmm);
uint8_t z_encoder_at_rotation_height(int32_t raw);
uint8_t z_floor_reachable(int32_t floor);
uint8_t arm_z_safe_for_rotate(void);
uint8_t arm_can_start_r(void);
uint8_t envelope_ok(uint8_t axis,float target);
void profile_move(uint8_t axis,uint32_t now);
void profile_motor_fault(uint8_t axis,uint8_t detail);
void profile_fault(uint8_t axis,uint8_t code);
void arm_issue_stop(uint8_t axis);
void arm_begin_move(uint8_t i,int32_t dest,uint16_t speed,uint16_t accel,uint8_t flags);
void leave_group(uint8_t axis);
void start_lift(const arm_lift_cmd_t *cmd,uint32_t now);
void lift_gate(uint32_t now);
void arch_tick(uint32_t now);
void arm_begin_home(uint8_t axis,uint8_t manual,uint32_t now);
void arm_home_poll(uint8_t axis,uint32_t now);
void arm_home_abort(uint8_t axis);
void arm_init_poll(uint8_t axis,uint32_t now);
void arm_r_request_drive_tune(void);
void arm_z_request_drive_tune(void);
#endif
