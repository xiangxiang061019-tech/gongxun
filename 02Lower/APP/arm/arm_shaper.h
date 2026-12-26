#ifndef ARM_SHAPER_H
#define ARM_SHAPER_H

/* Load-side natural frequency in Hz (not the measured damped frequency).
 * Calibrate these together. One setup per plan, no sampled delay buffers. */
#define ARM_R_ZV_FN_HZ 3.0f
#define ARM_R_ZV_ZETA  0.08f

#include "arm/arm_scurve.h"
#include <math.h>

typedef struct {
    float weight[2];
    float half_period, total;
} arm_shaper_t;

static inline bool arm_shaper_init(arm_shaper_t *s, const arm_scurve_t *c)
{
    const float fn = ARM_R_ZV_FN_HZ, z = ARM_R_ZV_ZETA;
    if (!(fn > 0.f && z >= 0.f && z < 1.f) || !isfinite(fn)) return false;
    const float beta = sqrtf(1.f-z*z);
    const float k = expf(-3.141592654f*z/beta);
    /* ZV: a half damped period reverses the first residual and reduces
     * its amplitude by k. Normalization preserves the commanded stroke. */
    s->weight[0] = 1.f/(1.f+k);
    s->weight[1] = 1.f-s->weight[0];
    s->half_period = .5f/(fn*beta);
    s->total = c->total + s->half_period;
    return isfinite(s->total);
}

/* Constant position extensions on both sides. Blend displacements from
 * the origin, never absolute encoder offsets. Snap exactly to the
 * analytic endpoints. A replacement brake already starts in shaped space. */
static inline arm_ref_t arm_shaper_at(const arm_shaper_t *s,
                                      const arm_scurve_t *c, float t)
{
    if (c->braking) return arm_scurve_at(c,t);
    if (t <= 0.f) return (arm_ref_t){c->start,0,0,0};
    if (t >= s->total) return (arm_ref_t){c->goal,0,0,0};
    arm_ref_t ref = {0};
    for (unsigned i=0; i<2; ++i) {
        const float x = t-(float)i*s->half_period;
        if (x <= 0.f) continue;
        const arm_ref_t part = arm_scurve_at(c,x);
        ref.p += s->weight[i]*(part.p-c->start);
        ref.v += s->weight[i]*part.v;
        ref.a += s->weight[i]*part.a;
        ref.j += s->weight[i]*part.j;
    }
    ref.p = fminf(fmaxf(c->start,c->goal),
                  fmaxf(fminf(c->start,c->goal),c->start+ref.p));
    ref.v = c->dir*fmaxf(0.f,c->dir*ref.v);
    return ref;
}

/* For a retarget or a stale observation only. STOP and faults revoke the
 * mailbox directly, without evaluating a shaper or a planned brake. */
static inline void arm_shaper_brake(arm_shaper_t *s, arm_scurve_t *c,
                                    float t, float a_max)
{
    if (c->braking || t >= s->total) return;
    arm_scurve_brake_from(c,arm_shaper_at(s,c,t),a_max);
    s->total = c->total;
}
#endif
