#ifndef ARM_STREAM_H
#define ARM_STREAM_H
#include "arm_shaper.h"
#include "arm/arm_control.h"
#include "config/config_app.h"

#define ARM_SAMPLE_MS 20U
#define ARM_DT (.001f*ARM_SAMPLE_MS)
#define ARM_TRANSIT_QUIET .45f
#define ARM_PRECISION_QUIET .28f

typedef struct {
    arm_scurve_t curve;
    arm_shaper_t shaper;
    const arm_scurve_t *extension;
    float extend_at;
    float v_max, a_max, previous, last_p, last_ref, correction, disturbance, rate_error;
    float error, last_ff, max_follow, cruise_ma, mean_corr;
    uint32_t epoch, next, stamp, motion_stamp, phase_stamp;
    float motion_pos, motion_ref;
    uint8_t started, sampled, precision, sent, axis, over_current;
} axis_stream_t;

static inline float arm_sat(float value,float limit)
{
    return fminf(limit,fmaxf(-limit,value));
}

static inline uint8_t arm_plan_axis(axis_stream_t *s,uint8_t axis,float from,float to,
    float speed,float accel,float pitch,float extension,uint8_t loaded,uint8_t precision)
{
    *s=(axis_stream_t){.precision=precision,.axis=axis};
    float vc=axis==ARM_AXIS_Z ? 600.f : axis==ARM_AXIS_X ? 360.f : precision ? 420.f : 520.f;
    float ac=axis==ARM_AXIS_Z ? 1500.f : axis==ARM_AXIS_X ? 800.f : precision ? 850.f : 1200.f;
    if (!(pitch>0.f && speed>0.f && accel>0.f)) return 0;
    s->v_max=fminf(MOTOR_BUS_X42S_MAX_RPM*10.f,floorf(fminf(vc,speed)*600.f/pitch))*pitch/600.f;
    s->a_max=fminf(65535.f,floorf(fminf(ac,accel)*60.f/pitch))*pitch/60.f;
    if (!(s->v_max>0.f && s->a_max>0.f)) return 0;
    float u=fminf(axis==ARM_AXIS_R ? .120f : .065f,
                  fmaxf(.030f,.22f*sqrtf(fabsf(to-from)/s->a_max)));
    /* Reserve acceleration margin for disturbance rejection and active R damping. */
    float planned_a=s->a_max*(axis==ARM_AXIS_R ? .90f : .94f);
    if (!arm_scurve_plan(&s->curve,from,to,s->v_max,planned_a,planned_a/u)) return 0;
    if (axis==ARM_AXIS_R && from!=to)
        return arm_shape_load(&s->shaper,&s->curve,extension,loaded,precision);
    return arm_shaper_make(&s->shaper,&s->curve,ARM_R_ZV_FN_HZ,1U);
}

static inline void arm_stretch_axis(axis_stream_t *s,float duration)
{
    if (duration<=s->shaper.total || !s->curve.total) return;
    float tail=(s->shaper.taps-1U)*s->shaper.half_period;
    arm_stretch(&s->curve,duration-tail);
    s->shaper.total=s->curve.total+tail;
}

static inline float arm_speed_envelope(float pos,float goal,float lo,float hi,
                                       float dir,float a_max)
{
    float d=fminf(dir*(goal-pos),dir>0 ? hi-pos : pos-lo);
    return sqrtf(2.f*a_max*fmaxf(0.f,d));
}

/* An arch may have an unfinished, stop-safe prefix when the two actual
 * horizontal ARRIVED flags become true. Join the vertical displacement with
 * zero initial v and a. The DOB and feedforward use the very same composite
 * reference, including for delayed samples before the join. */
static inline arm_ref_t arm_stream_at(const axis_stream_t *s,float t)
{
    arm_ref_t p=arm_shaper_at(&s->shaper,&s->curve,t);
    if (s->extension && t>=s->extend_at) {
        arm_ref_t q=arm_scurve_at(s->extension,t-s->extend_at);
        p.p+=q.p-s->extension->start;
        p.v+=q.v; p.a+=q.a; p.j+=q.j;
    }
    return p;
}

static inline float arm_stream_end(const axis_stream_t *s)
{
    return s->extension ? fmaxf(s->shaper.total,s->extend_at+s->extension->total) : s->shaper.total;
}

/* Sample-time observer. The residual is the measured mean velocity minus
 * the reference increment and previously applied control correction.
 * A constant gravity/friction bias is an additive velocity disturbance
 * downstream of the native speed loop. Do not integrate a clamped output. */
static inline void arm_observe(axis_stream_t *s,float position,uint32_t stamp)
{
    if (s->sampled && stamp==s->stamp) return;
    float t=.001f*(float)(int32_t)(stamp-s->epoch);
    arm_ref_t ref=arm_stream_at(s,t);
    float dt=.001f*(float)(stamp-s->stamp);
    s->error=ref.p-position;
    s->max_follow=fmaxf(s->max_follow,fabsf(s->error));
    if (s->sampled && dt>=.008f && dt<=.045f) {
        float v_err=((ref.p-s->last_ref)-(position-s->last_p))/dt;
        float r_alpha=s->axis==ARM_AXIS_R ? .55f : .45f;
        s->rate_error+=r_alpha*(arm_sat(v_err,35.f)-s->rate_error);
#if ARM_USE_DOB
        float est=-v_err-s->mean_corr;
        float bound=fminf(.18f*s->v_max,9.f);
        float alpha=dt/(dt+.040f);
        s->disturbance+=alpha*(arm_sat(est,bound)-s->disturbance);
#endif
    }
    s->last_p=position; s->last_ref=ref.p; s->stamp=stamp; s->sampled=1;
}

static inline float arm_velocity_step(axis_stream_t *s,float t,float position,
                                      float lo,float hi)
{
    const float dir=s->curve.dir;
    float decel=s->curve.down_jerk ? 1700.f:s->a_max;
    const float dv=(s->curve.down_jerk && t>=s->curve.duration[0]*2+s->curve.duration[1]
                    ? decel:s->a_max)*ARM_DT;
    arm_ref_t p=arm_stream_at(s,t);
    arm_ref_t next=arm_stream_at(s,t+ARM_DT);
    /* End-point velocity plus the trapezoidal quadrature correction.
     * Program the drive ramp to cover one sample rather than reaching
     * every intermediate setpoint immediately at maximum acceleration. */
    float mean=(next.p-p.p)/ARM_DT;
    float ff=next.v+(mean-.5f*(p.v+next.v));
    s->last_ff=ff;
    const float kp=s->axis==ARM_AXIS_R ? 4.5f : 8.f;
    const float kd=s->axis==ARM_AXIS_R ? .35f : .10f;
    float u=ff+arm_sat(kp*s->error+kd*s->rate_error-s->disturbance,18.f);
    u=s->previous+arm_sat(u-s->previous,dv);
    const float goal=s->extension ? s->extension->goal : s->curve.goal;
    float vmax=arm_speed_envelope(position,goal,lo,hi,dir,decel);
    /* Never reverse the stream. Leave a half-sample of braking reserve. */
    float reserve=decel*.010f;
    float cap=fminf(s->v_max,sqrtf(vmax*vmax+reserve*reserve)-reserve);
    u=dir*fminf(cap,fmaxf(0.f,dir*u));
    float correction=arm_sat(u-ff,18.f);
    s->mean_corr=.5f*(s->correction+correction);
    s->correction=correction;
    s->previous=u;
    return u;
}
#endif
