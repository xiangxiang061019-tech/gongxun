#ifndef R1_TRACKER_H
#define R1_TRACKER_H
#include "nav/traj_spline.h"

typedef struct { float xx,xy,xw,yy,yw,ww; } riccati_t;
typedef struct { vec3 samples[8]; uint8_t count,head; } smith_t;
vec3 smith_predict(smith_t *hist,vec3 q,vec3 sent,float delay);
vec3 ltv_lqr(riccati_t *p,const traj_ref_t *ref,vec3 predict,float dt);
typedef struct { vec3 normal; float h; } barrier_t;
unsigned corridor(const trajectory_t *t,vec3 q,barrier_t walls[12],float *min_h);
typedef struct { vec3 a; float b; } plane_t;
int qp_project(const plane_t *p,unsigned n,vec3 target,vec3 *answer);
typedef struct {
    vec3 result;
    float null;
    int16_t rpm[4];
    uint8_t limited,cbf,infeasible;
} allocation_t;
allocation_t allocate(const wheel_rls_t *r,vec3 wanted,const float prev[4],float trim,
                      float dt,const barrier_t *walls,unsigned count,float gamma);
#endif
