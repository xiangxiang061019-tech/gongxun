#ifndef ARM_SHAPER_H
#define ARM_SHAPER_H
#include "arm/arm_scurve.h"
#include <math.h>
#include <stdint.h>

/* Identified from live 50 Hz R-axis trace (~6.0 Hz at X=0, ~4.6 Hz at X=60 mm). */
#define ARM_R_ZV_FN_HZ 6.0f
#define ARM_R_ZV_ZETA .08f
#define ARM_R_LENGTH_INERTIA 2.80f
#define ARM_R_PAYLOAD_INERTIA .35f
#define ARM_R_EI_TOL .05f

typedef struct {
    float weight[3];
    float half_period, total, fn;
    uint8_t taps;
} arm_shaper_t;

static inline float arm_mode_hz(float x_mm, uint8_t loaded)
{
    float r=fminf(1.5f,fmaxf(0.f,x_mm/120.f));
    return ARM_R_ZV_FN_HZ/sqrtf(1.f+ARM_R_LENGTH_INERTIA*r*r+
        (loaded ? ARM_R_PAYLOAD_INERTIA : 0.f));
}

/* Positive, normalized damped taps. EI places two nearby zeros on
 * either side of the fitted mode. Never convolve emergency braking. */
static inline bool arm_shaper_make(arm_shaper_t *s,const arm_scurve_t *c,
                                  float fn, uint8_t taps)
{
    const float z=ARM_R_ZV_ZETA;
    if (!(fn>0.f && z>=0.f && z<1.f) || !isfinite(fn) || !taps || taps>3) return false;
    const float beta=sqrtf(1.f-z*z);
    const float k=expf(-3.141592654f*z/beta);
    *s=(arm_shaper_t){.fn=fn,.taps=taps,.half_period=.5f/(fn*beta)};
    float a=1.f,b=0.f,d=0.f;
    if (taps==2) b=k;
    if (taps==3) {
        b=2.f*k*(1.f-ARM_R_EI_TOL)/(1.f+ARM_R_EI_TOL);
        d=k*k;
    }
    float sum=a+b+d;
    s->weight[0]=a/sum; s->weight[1]=b/sum;
    s->weight[2]=d/sum;
    s->total=c->total+(taps-1U)*s->half_period;
    return isfinite(s->total);
}

static inline void arm_stretch(arm_scurve_t *c,float total)
{
    if (total<=c->total || !(c->total>0.f)) return;
    float q=c->total/total;
    for (unsigned i=0;i<7;++i) c->duration[i]/=q;
    c->peak_v*=q; c->peak_a*=q*q; c->jerk*=q*q*q; c->down_jerk*=q*q*q;
    c->total=total;
}

static inline bool arm_shape_load(arm_shaper_t *s,arm_scurve_t *c,
                                  float extension,uint8_t loaded,uint8_t precision)
{
    (void)precision;
    float fn=arm_mode_hz(extension,loaded);
    /* Always apply 3-tap EI shaper on R (+/-22% modal robustness; ~167 ms at 6 Hz). */
    return arm_shaper_make(s,c,fn,3U);
}

static inline arm_ref_t arm_shaper_at(const arm_shaper_t *s,const arm_scurve_t *c,float t)
{
    if (t<=0.f) return (arm_ref_t){c->start,0,0,0};
    if (t>=s->total) return (arm_ref_t){c->goal,0,0,0};
    arm_ref_t ref={0};
    for (unsigned i=0;i<s->taps;++i) {
        float x=t-i*s->half_period;
        if (x<=0.f) continue;
        const arm_ref_t p=arm_scurve_at(c,x);
        ref.p+=s->weight[i]*(p.p-c->start); ref.v+=s->weight[i]*p.v;
        ref.a+=s->weight[i]*p.a; ref.j+=s->weight[i]*p.j;
    }
    ref.p=fminf(fmaxf(c->start,c->goal),fmaxf(fminf(c->start,c->goal),c->start+ref.p));
    ref.v=c->dir*fmaxf(0.f,c->dir*ref.v);
    return ref;
}

#endif
