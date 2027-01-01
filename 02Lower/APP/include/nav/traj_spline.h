#ifndef TRAJ_SPLINE_H
#define TRAJ_SPLINE_H
#include "nav/motion.h"
enum { TRAJ_FLAG_FAST_DOCK=0x0001U };
enum { PURE_TURN=1, ZONE_DEPART=2, ZONE_RETURN=4, CBF_EN=8, ROLLING_EXIT=16 };
enum { T_IDLE,T_LOADING,T_READY,T_RUNNING,T_DONE,T_ABORTED,T_FAULT };
enum { TE_OK,TE_LEASE,TE_TIMEOUT,TE_OPS,TE_ACTUATOR,TE_PATH,TE_BARRIER,TE_EPOCH };
#define ARC_CELLS 16
typedef struct {
    float dt[7],jerk[7],total,length,v0,vf;
} s_curve_t;
typedef struct {
    vec3 pos,vel,tangent;
    float curvature,u,s;
} traj_ref_t;
/* Prepared at upload time. SEG transitions never integrate a spline or run
 * a peak-speed search in the high-priority control tick. */
typedef struct {
    float arc[ARC_CELLS+1],dt[5],jerk,length,total,stretch;
    uint8_t linear;
} segment_plan_t;
typedef struct {
    traj_begin_t head;
    traj_seg_t seg[24];
    uint8_t state,err,loaded,index,settle,owner;
    uint16_t crc;
    uint32_t start_ms,pulse_ms;
    float elapsed,completed;
    segment_plan_t plan[24];
    s_curve_t law;
    traj_ref_t ref;
    float cte,yaw_err,min_h;
    /* Alternate dwell requires independently slow wheels and fresh OPS. */
    uint8_t limits,slow_wheels,quiet,stale;
    vec3 quiet_error,quiet_speed;
    uint32_t checked_stamp;
    traj_begin_t nudge; /* A temporary plan never replaces the uploaded transform. */
} trajectory_t;
static inline const traj_begin_t *traj_frame(const trajectory_t *t)
{
    return t->nudge.token ? &t->nudge : &t->head;
}
uint8_t scurve_plan(s_curve_t *p,float length,float v0,float vmax,float vf,float a);
float scurve_eval(const s_curve_t *p,float t,float *v);
void hermite(const traj_seg_t *s,float u,vec3 *q,vec3 *d,vec3 *dd);
uint8_t traj_upload(trajectory_t *t,const uint8_t *p,uint16_t n,unsigned port);
uint8_t traj_action(trajectory_t *t,const traj_ctrl_t *cmd,vec3 ops,uint32_t now,unsigned port);
vec3 traj_map(const traj_begin_t *h,vec3 ops);
uint8_t traj_tick(trajectory_t *t,vec3 q,vec3 speed,float dt,uint32_t now);
void traj_halt(trajectory_t *t,uint8_t err);
#endif
