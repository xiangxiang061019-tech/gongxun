#ifndef V6_MOTION_H
#define V6_MOTION_H
#include <math.h>
#include <stdint.h>
#include "config/config_app.h"
#include "ops/ops_link.h"

#define PI_F 3.14159265358979323846f
#define RAD (PI_F/180.f)
#define ARM_M (CHASSIS_EFFECTIVE_ARM_MM*.001f)
#define WHEEL_MAX (10.f*CHASSIS_WHEEL_LIMIT_RPM*CHASSIS_WHEEL_MPS_PER_X10)
#define WHEEL_ACC (10.f*CHASSIS_WHEEL_RAMP_RPM_S*CHASSIS_WHEEL_MPS_PER_X10)
typedef struct { float x,y,w; } vec3;
static inline float clip(float a,float lo,float hi) { return a<lo ? lo : (a>hi ? hi:a); }
static inline float wrap(float a) {
    if(fabsf(a)>3*PI_F) a=fmodf(a,2*PI_F);
    if(a>PI_F) a-=2*PI_F;
    if(a< -PI_F) a+=2*PI_F;
    return a;
}
static inline float sq(float x) { return x*x; }
static inline float norm(float x,float y) { return sqrtf(x*x+y*y); }
static inline float dot(vec3 a,vec3 b) { return a.x*b.x+a.y*b.y+a.w*b.w; }
static inline vec3 add(vec3 a,vec3 b) { return (vec3){a.x+b.x,a.y+b.y,a.w+b.w}; }
static inline vec3 mul(vec3 a,float k) { return (vec3){a.x*k,a.y*k,a.w*k}; }
static inline vec3 diff(vec3 a,vec3 b) { return (vec3){a.x-b.x,a.y-b.y,a.w-b.w}; }
static inline vec3 rot(vec3 a,float c,float s) { return (vec3){c*a.x-s*a.y,s*a.x+c*a.y,a.w}; }
static inline vec3 rotate(vec3 a,float theta)
{
    return theta==0.f ? a:rot(a,cosf(theta),sinf(theta));
}
/* Half away from zero, including the adjacent representable numbers.
 * Split before rounding so x+0.5 cannot push 0.49999997 up to 1. */
static inline int16_t short_sat(float x)
{
    if(!(x<32767.f)) return x==x ? 32767:0;
    if(x<=-32768.f) return -32768;
    int32_t y=(int32_t)x;
    float part=x-(float)y;
    return (int16_t)(y+(part>=.5f)-(part<=-.5f));
}

typedef struct {
    float kx,ky,kw,cwx;
    float px,py,pww,pwx,pxx;
    uint32_t updates;
} wheel_rls_t;
void rls_reset(wheel_rls_t *r);
enum { RLS_STALE, RLS_SYNC, RLS_POLLED };
void rls_update(wheel_rls_t *r,vec3 wheel,vec3 obs,float residual,uint8_t sample);
vec3 wheel_body(const float wheel[4],const wheel_rls_t *r,float *residual);
void wheel_rows(const wheel_rls_t *r,vec3 rows[4]);
void wheel_read(const int16_t rpm[4],float wheel[4],uint8_t measured);

typedef struct {
    float x[6],P[6][6],w;
    uint16_t epoch,scale_id;
    uint32_t tick,stamp,accepted,hard,soft;
    uint8_t valid,fused,reset,gyro,slip;
    float yaw_offset_rad;
} pose_ekf_t;
void pose_predict(pose_ekf_t *e,float dt,float rate,vec3 sent,uint8_t drive);
uint8_t pose_sample(pose_ekf_t *e,const ops_sample_t *s,vec3 sent,uint8_t drive,uint8_t cutover);
void pose_ekf_wheel_update(pose_ekf_t *e,const float wheels[4],const wheel_rls_t *r);

#endif
