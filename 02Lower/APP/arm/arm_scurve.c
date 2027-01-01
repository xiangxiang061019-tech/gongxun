#include "arm/arm_scurve.h"
#include <math.h>
#include <stddef.h>

static float lesser(float a, float b) { return a < b ? a : b; }

bool arm_scurve_plan(arm_scurve_t *c, float from, float to,
                     float v_max, float a_max, float j_max)
{
    if (c == NULL || !isfinite(from) || !isfinite(to) ||
        !isfinite(v_max) || !isfinite(a_max) || !isfinite(j_max) ||
        v_max <= 0.0f || a_max <= 0.0f || j_max <= 0.0f) return false;
    *c = (arm_scurve_t){0};
    c->start = from;
    c->goal = to;
    c->dir = to >= from ? 1.0f : -1.0f;
    const float d = fabsf(to - from);
    if (!d) return true;

    /* Let u be the jerk interval, b=u+constant acceleration, h=u+b.
     * v_peak = J*u*b, d = v_peak*(h+cruise). First try the velocity
     * limit. For short moves solve b*(b+u)=d/A or 2*J*u^3=d. */
    float u = lesser(a_max / j_max, sqrtf(v_max / j_max));
    float a = j_max * u;
    float b = v_max / a;
    float cruise = d / v_max - (u + b);
    if (cruise < 0.0f) {
        cruise = 0.0f;
        if (d < 2.0f * a * u * u) {
            u = cbrtf(0.5f * d / j_max);
            b = u;
        } else {
            b = 0.5f * (sqrtf(u*u + 4.0f*d/a) - u);
        }
    }
    const float flat = b > u ? b-u : 0.0f;
    const float h = 2.0f*u + flat;
    c->duration[0] = c->duration[2] = c->duration[4] = c->duration[6] = u;
    c->duration[1] = c->duration[5] = flat;
    c->duration[3] = cruise;
    c->total = 2.0f*h + cruise;
    c->peak_v = d / (h + cruise);
    c->peak_a = c->peak_v / (u + flat);
    c->jerk = c->peak_a / u;
    return u > 0.0f && isfinite(c->total) && isfinite(c->jerk);
}

/* Exact constant-jerk polynomial for unequal rise and fall halves. */
static void integrate(arm_ref_t *s, float dt, float j)
{
    s->p += dt * (s->v + dt * (0.5f*s->a + dt*j/6.0f));
    s->v += dt * (s->a + 0.5f*dt*j);
    s->a += j*dt;
    s->j = j;
}

arm_ref_t arm_scurve_at(const arm_scurve_t *c, float seconds)
{
    if (seconds >= c->total) return (arm_ref_t){c->goal, 0, 0, 0};
    if (seconds < 0.0f) seconds = 0.0f;
    if(c->down_jerk) {
        arm_ref_t s={c->start,0,0,0};
        const float up=-c->jerk,dn=c->down_jerk;
        const float jerk[7]={up,0,-up,0,dn,0,-dn};
        for(unsigned i=0;i<7 && seconds>0;i++) {
            float step=lesser(seconds,c->duration[i]);
            integrate(&s,step,jerk[i]);
            seconds-=step;
        }
        return s;
    }
    /* Reflect around T/2 to avoid cancellation near the destination. */
    bool end = seconds > c->total * 0.5f;
    float t = end ? c->total-seconds : seconds;
    const float u = c->duration[0], b = u+c->duration[1], h = u+b;
    const float j = c->jerk, a = c->peak_a, v = c->peak_v;
    arm_ref_t s;
    if (t < u) {
        s = (arm_ref_t){j*t*t*t/6.0f, 0.5f*j*t*t, j*t, j};
    } else if (t < b) {
        float x = t - 0.5f*u;
        s = (arm_ref_t){a*(0.5f*x*x + u*u/24.0f), a*x, a, 0};
    } else if (t < h) {
        float x = h - t;
        s = (arm_ref_t){v*(t-0.5f*h) + j*x*x*x/6.0f, v-0.5f*j*x*x, j*x, -j};
    } else {
        s = (arm_ref_t){v*(t-0.5f*h), v, 0, 0};
    }
    s.p = end ? c->goal-c->dir*s.p : c->start+c->dir*s.p;
    s.v *= c->dir;
    s.a *= end ? -c->dir : c->dir;
    s.j *= c->dir;
    return s;
}

/* For a given peak velocity, distance is v*(Ta+Td)/2. Reduce peak
 * speed continuously for the triangular-jerk regime on either side. */
static float half_time(float *dt,float v,float a,float u)
{
    dt[0]=dt[2]=fminf(u,sqrtf(v*u/a));
    dt[1]=fmaxf(0,v/a-dt[0]);
    return 2*dt[0]+dt[1];
}
bool arm_short_drop(arm_scurve_t *c,float from,float to,float vmax)
{
    float d=from-to;
    if(!(d>0 && d<=25.0001f && vmax>0 && isfinite(vmax))) return false;
    *c=(arm_scurve_t){.start=from,.goal=to,.dir=-1,.jerk=2600.f/.015f,.down_jerk=1700.f/.022f};
    float lo=0,hi=vmax,t=0;
    for(unsigned i=0;i<25;i++) {
        float v=i==0 ? hi:.5f*(lo+hi);
        t=half_time(c->duration,v,2600,.015f)+half_time(c->duration+4,v,1700,.022f);
        if(.5f*v*t>d) hi=v;
        else { lo=v; if(!i) break; }
    }
    if(lo<=0) return false;
    t=half_time(c->duration,lo,2600,.015f)+half_time(c->duration+4,lo,1700,.022f);
    c->peak_v=lo;
    c->peak_a=c->duration[0]*c->jerk;
    c->duration[3]=fmaxf(0,d/lo-.5f*t);
    c->total=t+c->duration[3];
    return true;
}
