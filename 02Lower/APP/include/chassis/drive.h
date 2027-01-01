#ifndef R1_DRIVE_H
#define R1_DRIVE_H
#include "nav/tracker.h"
#include "chassis/ladrc.h"
typedef struct {
    vec3 last,mean;
    uint8_t count,hold;
} dock_check_t;
typedef struct {
    int32_t x,y,yaw;
    float rate;
} fit_pose_t;
typedef struct {
    fit_pose_t pose[4];
    uint8_t head,count,gyros;
} fit_window_t;
typedef struct {
    trajectory_t path;
    pose_ekf_t ekf;
    wheel_rls_t rls;
    riccati_t gain;
    smith_t history;
    ladrc_t adrc;
    ops_sample_t last;
    vec3 applied,observed,measurement,prior_wheel;
    float cmd[4],wheel[4],residual,observation_angle;
    uint32_t age,obs_stamp;
    uint8_t changed,learn,active,stable;
    allocation_t output;
    dock_check_t dock;
    fit_window_t fit;
} drive_t;
void drive_reset(drive_t *d);
void drive_idle(drive_t *d);
void drive_inputs(drive_t *d,const int16_t sent[4],const int16_t measured[4],uint32_t age);
uint8_t drive_sample(drive_t *d,const ops_sample_t *s);
void drive_fuse(drive_t *d,uint32_t now);
vec3 drive_pose(const drive_t *d);
vec3 drive_speed(const drive_t *d);
void drive_step(drive_t *d,vec3 manual,uint8_t enabled,uint32_t now,float dt);
#endif
