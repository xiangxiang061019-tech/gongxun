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

/* Exact constant-jerk polynomial, used for the three braking segments. */
static void integrate(arm_ref_t *s, float dt, float j)
{
    s->p += dt * (s->v + dt * (0.5f*s->a + dt*j/6.0f));
    s->v += dt * (s->a + 0.5f*dt*j);
    s->a += j*dt;
    s->j = j;
}

static arm_ref_t brake_at(const arm_scurve_t *c, float t)
{
    arm_ref_t s = {c->start, c->initial_v, c->initial_a, 0.0f};
    for (unsigned i = 0; i < 3; ++i) {
        float dt = lesser(t, c->duration[i]);
        integrate(&s, dt, ((float)i - 1.0f)*c->dir*c->jerk);
        t -= dt;
        if (t <= 0.0f) break;
    }
    return s;
}

arm_ref_t arm_scurve_at(const arm_scurve_t *c, float seconds)
{
    if (seconds >= c->total) return (arm_ref_t){c->goal, 0, 0, 0};
    if (seconds < 0.0f) seconds = 0.0f;
    if (c->braking) return brake_at(c, seconds);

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

void arm_scurve_brake(arm_scurve_t *c, float seconds, float a_max)
{
    if (c->braking || seconds >= c->total) return;
    arm_scurve_brake_from(c,arm_scurve_at(c,seconds),a_max);
}

void arm_scurve_brake_from(arm_scurve_t *c, arm_ref_t s, float a_max)
{
    const float v = c->dir*s.v, a = c->dir*s.a, j = c->jerk;
    /* Ramp a down to -B, hold if limited, return to zero. The removed
     * speed is (2*B^2-a^2)/(2*J) + B*hold. No reversal at v=0. */
    float B = lesser(a_max, sqrtf(j*v + 0.5f*a*a));
    float hold = B > 0.0f ? (v + (0.5f*a*a-B*B)/j)/B : 0.0f;
    c->braking = true;
    c->initial_a = s.a;
    c->initial_v = s.v;
    c->start = s.p;
    c->duration[0] = a+B > 0.0f ? (a+B)/j : 0.0f;
    c->duration[1] = hold > 0.0f ? hold : 0.0f;
    c->duration[2] = B/j;
    for (unsigned i=3; i<7; ++i) c->duration[i] = 0.0f;
    c->total = c->duration[0]+c->duration[1]+c->duration[2];
    c->goal = brake_at(c, c->total).p;
}
