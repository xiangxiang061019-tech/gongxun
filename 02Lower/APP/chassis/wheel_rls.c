#include "nav/motion.h"
#define LAMBDA_SYNC   .996f
#define LAMBDA_POLLED .998f

void rls_reset(wheel_rls_t *r)
{
    *r=(wheel_rls_t){1,1,1,1,12,12,12,0,12,0};
}

static void fit(float *k,float *p,float x,float y,float lambda)
{
    if(fabsf(x)<.055f) return;
    float g=*p*x/(lambda+x*x*(*p));
    *k=clip(*k+g*clip(y-*k*x,-.12f,.12f),.85f,1.15f);
    *p=clip((1-g*x)*(*p)/lambda,.0001f,100);
}

void rls_update(wheel_rls_t *r,vec3 wheel,vec3 obs,float residual,uint8_t sample)
{
    if(!sample || !(residual<.025f) ||
       !isfinite(obs.x+obs.y+obs.w+wheel.x+wheel.y+wheel.w)) return;
    /* At 100 Hz, sqrt(0.992) ~= 0.996 preserves the 2.5 s horizon for sync
     * samples; 0.998 halves steady-state gain on 4x-overlapping polled secants. */
    float lambda=sample==RLS_POLLED ? LAMBDA_POLLED:LAMBDA_SYNC;
    fit(&r->kx,&r->px,wheel.x,obs.x,lambda);
    fit(&r->ky,&r->py,wheel.y,obs.y,lambda);
    /* The four reported multipliers share the [0.85,1.15] range. The
     * physical longitudinal-to-yaw gain is (cwx-1) radians/metre. */
    float w=wheel.w,x=wheel.x;
    if(fabsf(w)+fabsf(x)>.09f) {
        float a=r->pww*w+r->pwx*x, b=r->pwx*w+r->pxx*x;
        float inv=1.f/(lambda+w*a+x*b);
        float z=clip(obs.w-r->kw*w-(r->cwx-1.f)*x,-.35f,.35f)*inv;
        r->kw=clip(r->kw+a*z,.85f,1.15f);
        r->cwx=clip(r->cwx+b*z,.85f,1.15f);
        r->pww=(r->pww-a*a*inv)/lambda;
        r->pwx=(r->pwx-a*b*inv)/lambda;
        r->pxx=(r->pxx-b*b*inv)/lambda;
        float peak=fmaxf(r->pxx,r->pww);
        if(peak>100.f) {
            float scale=100.f/peak;
            r->pww*=scale; r->pwx*=scale; r->pxx*=scale;
        }
    }
    ++r->updates;
}

void wheel_read(const int16_t rpm[4],float wheel[4],uint8_t measured)
{
    static const int cmd[]={CHASSIS_DIR_SIGN_0,CHASSIS_DIR_SIGN_1,CHASSIS_DIR_SIGN_2,CHASSIS_DIR_SIGN_3};
    static const int fb[]={CHASSIS_FEEDBACK_SIGN_0,CHASSIS_FEEDBACK_SIGN_1,CHASSIS_FEEDBACK_SIGN_2,CHASSIS_FEEDBACK_SIGN_3};
    for(unsigned i=0;i<4;i++)
        wheel[i]=rpm[i]*CHASSIS_WHEEL_MPS_PER_X10*(float)(cmd[i]*(measured?fb[i]:1));
}

vec3 wheel_body(const float v[4],const wheel_rls_t *r,float *residual)
{
    float x=.25f*(v[0]+v[1]+v[2]+v[3]);
    float y=(.25f/CHASSIS_SLIDE_RATIO)*(-v[0]+v[1]-v[2]+v[3]);
    float w=(.25f/ARM_M)*(-v[0]+v[1]+v[2]-v[3]);
    if(residual) *residual=.5f*fabsf((v[0]+v[1])-(v[2]+v[3]));
    if(!r) return (vec3){x,y,w};
    return (vec3){r->kx*x,r->ky*y,r->kw*w+(r->cwx-1.f)*x};
}

void wheel_rows(const wheel_rls_t *r,vec3 rows[4])
{
    /* Three divisions per group. Opposite wheel pairs share the same
     * corrected longitudinal term and are exact sign flips in Y. */
    float a=ARM_M/r->kw,y=CHASSIS_SLIDE_RATIO/r->ky,delta=a*(r->cwx-1.f);
    float inv=1.f/r->kx,l=(1.f+delta)*inv,rgt=(1.f-delta)*inv;
    rows[0]=(vec3){l,-y,-a};
    rows[1]=(vec3){rgt,y,a};
    rows[2]=(vec3){rgt,-y,a};
    rows[3]=(vec3){l,y,-a};
}
