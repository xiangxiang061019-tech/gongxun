#ifndef CHASSIS_TRACTION_H
#define CHASSIS_TRACTION_H

/* R5.11. Single writer: ChassisTask. No clock, I/O or actuator access here.
 * Body velocities in mm/s. w is yaw speed times the wheel arm, also mm/s.
 * Wheel histories contain electrical 0.1 RPM, not ROS commands. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "config/config_app.h"
#include "ops/ops_link.h"

#define TC_RAD_PER_DEG 0.01745329252f
#define TC_ARM_MM (CHASSIS_HALF_LENGTH_MM+CHASSIS_HALF_WIDTH_MM)
#define TC_MM_PER_COUNT (1000.f*CHASSIS_WHEEL_MPS_PER_X10)
#define TC_POSE_AGE_MS 40U
#define TC_GYRO_AGE_MS 35U
#define TC_LAG_MS 165U
#define TC_LAG_RADIUS_MS 15U
#define TC_CMD_SLOTS 18U
#define TC_RPM_SLOTS 14U
#define TC_ATTACK .048f
#define TC_RETURN .009f
#define TC_FLOOR .60f
#define TC_ENTER .265f
#define TC_EXIT .135f
#define TC_CONFIRM 3U
#define TC_RELEASE 6U
#define TC_HOLD_P 5.5f
#define TC_HOLD_D .90f
#define TC_HOLD_RETURN_GAIN .15f
#define TC_HOLD_LIMIT_DPS 3.0f
#define TC_HOLD_DEADBAND_DEG .03f
#define TC_HOLD_TRACK_DPS .10f
#define TC_HOLD_RATE_DPS .30f
#define TC_AX 2.10f
#define TC_AY 1.10f
#define TC_AW 7.25f
/* In 30 ms a wheel can receive two normal 20 ms acceleration increments.
 * Keep enough authority for the fastest loaded wheel on mixed starts. */
#define TC_MIXED_STEP ((CHASSIS_WHEEL_RAMP_RPM_S*CHASSIS_WHEEL_UPDATE_MS)/200U)
#define TC_EXTERNAL 1U
#define TC_ROUTE 2U

typedef struct { float x,y,w; } tc_body_t;
typedef struct { uint32_t stamp; tc_body_t u; } tc_sample_t;
typedef struct { uint32_t stamp; int16_t rpm; } tc_encoder_t;
typedef struct {
    tc_encoder_t sample[TC_RPM_SLOTS];
    uint8_t count,head;
} tc_wheel_t;
typedef struct {
    tc_sample_t history[TC_CMD_SLOTS];
    tc_wheel_t wheel[4];
    uint32_t stamp,sequence,generation,lease;
    tc_body_t measured,reference,encoder,slip;
    float x,y,yaw,rate,scale,hold_yaw_deg,correction,applied,yaw_fraction;
    int16_t last_peak;
    uint8_t owner,seen,fresh,hold,active,enter,exit,head,count,encoder_mask;
    uint8_t direction,isolated,launch;
} tc_state_t;
static tc_state_t traction;
static const int8_t tc_dir[4]={CHASSIS_DIR_SIGN_0,CHASSIS_DIR_SIGN_1,
                                CHASSIS_DIR_SIGN_2,CHASSIS_DIR_SIGN_3};

static float tc_wrap(float v)
{
    /* Bounded work for absolute OPS headings and wrap across +/-180. */
    if (v>180.f || v< -180.f) v-=360.f*floorf((v+180.f)/360.f);
    return v;
}

static void tc_clear(void)
{
    if (traction.seen || traction.owner || traction.isolated || traction.last_peak || traction.scale!=1.f) {
        memset(&traction,0,sizeof(traction));
        traction.scale=1.f;
    }
}

static tc_body_t tc_inverse(const int16_t q[4])
{
    const float k=.25f*TC_MM_PER_COUNT;
    float a=q[0]*tc_dir[0], b=q[1]*tc_dir[1], c=q[2]*tc_dir[2], d=q[3]*tc_dir[3];
    return (tc_body_t){k*(a+b+c+d),k*(-a+b-c+d),k*(-a+b+c-d)};
}

static void tc_remember(uint32_t now,const int16_t target[4])
{
    tc_state_t *s=&traction;
    if (!s->seen) return;
    s->history[s->head]=(tc_sample_t){now,tc_inverse(target)};
    s->head=(uint8_t)((s->head+1U)%TC_CMD_SLOTS);
    if (s->count<TC_CMD_SLOTS) ++s->count;
}

static void tc_wheel_sample(unsigned i, int16_t rpm,uint32_t stamp)
{
    if (!traction.seen) return;
    tc_wheel_t *w=&traction.wheel[i];
    if (w->count && (int32_t)(stamp-w->sample[(w->head+TC_RPM_SLOTS-1U)%TC_RPM_SLOTS].stamp)<=0)
        return;
    w->sample[w->head]=(tc_encoder_t){stamp,rpm};
    w->head=(uint8_t)((w->head+1U)%TC_RPM_SLOTS);
    if (w->count<TC_RPM_SLOTS) ++w->count;
}

/* Zero-order hold for feed-forward. Never borrow a future setpoint. */
static int tc_lagged(uint32_t when,tc_body_t *v)
{
    const tc_state_t *s=&traction;
    for (unsigned k=0;k<s->count;++k) {
        const tc_sample_t *p=&s->history[(s->head+TC_CMD_SLOTS-1U-k)%TC_CMD_SLOTS];
        if (when-p->stamp<=30U) { *v=p->u; return 1; }
    }
    return 0;
}

/* Interpolate each independently stamped wheel about the SAME instant.
 * A stale or impossible wheel never supplies the missing wheel of a group. */
static uint8_t tc_wheel_body(uint32_t when,tc_body_t *v)
{
    int16_t rpm[4]={0};
    uint8_t valid=0U;
    for (unsigned i=0;i<4;++i) {
        const tc_wheel_t *w=&traction.wheel[i];
        const tc_encoder_t *later=NULL;
        for (unsigned k=0;k<w->count;++k) {
            const tc_encoder_t *p=&w->sample[(w->head+TC_RPM_SLOTS-1U-k)%TC_RPM_SLOTS];
            if ((int32_t)(when-p->stamp)<0) {later=p;continue;}
            uint32_t dt=when-p->stamp;
            if (dt>150U) break;
            int16_t value=p->rpm;
            if (later && dt) {
                uint32_t span=later->stamp-p->stamp;
                if (!span || span>160U) break;
                value=(int16_t)lroundf(p->rpm+(later->rpm-p->rpm)*(float)dt/(float)span);
            } else if (dt>45U) break;
            if (value>2800 || value< -2800) break;
            rpm[i]=value;
            valid|=(uint8_t)(1U<<i);
            break;
        }
    }
    *v=valid==15U ? tc_inverse(rpm) : (tc_body_t){0};
    return valid;
}

static float tc_min_same(float a,float b)
{
    if (a*b<=0.f) return 0.f;
    return copysignf(fminf(fabsf(a),fabsf(b)),a);
}

/* The RK lateral gain is a wire multiplier. Static roller losses are not
 * traction loss. Allow ordinary low-speed and dry-floor inefficiency. */
static float tc_slip(float reference,float measured,float threshold)
{
    if (fabsf(reference)<threshold) return 0.f;
    return fminf(1.f,fmaxf(0.f,1.f-(measured*copysignf(1.f,reference)+3.f)/fabsf(reference)));
}

static void tc_regulate(uint32_t middle)
{
    tc_state_t *s=&traction;
    tc_body_t a,b,c;
    uint32_t t=middle-TC_LAG_MS;
    /* Compare a delayed derivative with the LOWER consistent magnitude
     * over 150..180 ms. Include the motion filter's group delay. */
    if (!tc_lagged(t-TC_LAG_RADIUS_MS,&a) || !tc_lagged(t,&b) ||
        !tc_lagged(t+TC_LAG_RADIUS_MS,&c)) return;
    tc_body_t r={tc_min_same(tc_min_same(a.x,b.x),c.x),
                 tc_min_same(tc_min_same(a.y,b.y),c.y),
                 tc_min_same(tc_min_same(a.w,b.w),c.w)};
    /* A deceleration can precede its delayed sample on a faster floor.
     * Never diagnose the discarded part of that command as wheel slip. */
    tc_body_t live=s->history[(s->head+TC_CMD_SLOTS-1U)%TC_CMD_SLOTS].u;
    r.x=tc_min_same(r.x,live.x);
    r.y=tc_min_same(r.y,live.y);
    r.w=tc_min_same(r.w,live.w);
    s->encoder_mask=tc_wheel_body(t,&s->encoder);
    /* Under-speed with matching motor feedback is actuator lag, not
     * evidence of a spinning tyre. Require a stronger deficit if blind. */
    if (s->encoder_mask==15U) {
        r.x=tc_min_same(r.x,s->encoder.x);
        r.y=tc_min_same(r.y,s->encoder.y);
        r.w=tc_min_same(r.w,s->encoder.w);
    }
    /* Do not demand 1/.78 more than the kinematic wheel rate: a raw
     * external turn can be sent without the RK small-turn calibration. */
    s->reference=(tc_body_t){.95f*r.x,r.y/SLIDE_NOMINAL,r.w};
    /* Do not interpret a speed reduction made by TCS itself as recovery.
     * Once engaged, retain observability down to the minimum scale. */
    float speed_gate=(s->active || s->scale<1.f) ? TC_FLOOR : 1.f;
    s->slip=(tc_body_t){tc_slip(s->reference.x,s->measured.x,65.f*speed_gate),
                        tc_slip(s->reference.y,s->measured.y,33.f*speed_gate),
                        tc_slip(s->reference.w,s->measured.w,90.f*speed_gate)};
    /* Do not let a small lateral component on a fast bend dominate
     * the common scale. Keep both actual and estimated slip for tests. */
    float size=fmaxf(fabsf(s->reference.x),fabsf(s->reference.y));
    float peak=fmaxf(s->slip.x*fminf(1.f,2.f*fabsf(s->reference.x)/fmaxf(size,1.f)),
                     s->slip.y*fminf(1.f,2.f*fabsf(s->reference.y)/fmaxf(size,1.f)));
    /* No spurious spin intervention for the small corrective yaw on a line. */
    if (fabsf(r.w)>fabsf(r.x)+fabsf(r.y)) peak=fmaxf(peak,s->slip.w);
    float threshold=s->encoder_mask==15U ? TC_ENTER : .41f;
    if (peak>threshold) {
        s->exit=0U;
        if (s->enter<TC_CONFIRM) ++s->enter;
        if (s->enter>=TC_CONFIRM) s->active=1U;
    } else {
        s->enter=0U;
        if (peak<TC_EXIT) {
            if (s->exit<TC_RELEASE) ++s->exit;
            if (s->exit>=TC_RELEASE) s->active=0U;
        } else s->exit=0U;
    }
    if (s->active && peak>TC_EXIT) {
        float target=fmaxf(TC_FLOOR,1.f-.78f*peak);
        s->scale=fminf(s->scale,fmaxf(s->scale-TC_ATTACK,target));
    } else if (!s->active && s->exit>=TC_RELEASE)
        s->scale=fminf(1.f,s->scale+TC_RETURN);
}

static void tc_unlock(void)
{
    traction.hold=0U;
    traction.hold_yaw_deg=traction.correction=traction.yaw_fraction=0.f;
}

/* The field raw OPS frame is body-forward raw X, body-left raw Y at
 * zero yaw. During navigation, use the transformed pose of the route
 * observer, so uploaded axis signs and map origins remain authoritative. */
static void tc_observe(const ops_pose_t *p,uint32_t now,uint8_t owner,uint32_t lease,
                       float x,float y,float heading)
{
    tc_state_t *s=&traction;
    if (!p->valid || !p->ready || now-p->last_pose_ms>TC_POSE_AGE_MS ||
        !isfinite(x) || !isfinite(y) || !isfinite(heading) || fabsf(heading)>1.e6f) {
        tc_clear();
        return;
    }
    if (s->seen && (owner!=s->owner || lease!=s->lease || p->generation!=s->generation)) {
        tc_clear();
        return;
    }
    heading=tc_wrap(heading);
    if (!s->seen) {
        s->scale=1.f;
        s->seen=1U; s->owner=owner; s->lease=lease; s->generation=p->generation;
        s->x=x; s->y=y; s->yaw=heading; s->sequence=p->sequence; s->stamp=p->last_pose_ms;
        s->fresh=1U;
        return;
    }
    uint32_t dt=p->last_pose_ms-s->stamp;
    uint32_t dn=p->sequence-s->sequence;
    if (!dn && !dt && x==s->x && y==s->y && heading==s->yaw) {
        s->fresh=0U;
        if (!p->yaw_rate_valid || now-p->yaw_rate_ms>TC_GYRO_AGE_MS)
            s->rate=s->yaw_fraction=0.f;
        return;
    }
    float dx=x-s->x,dy=y-s->y,da=tc_wrap(heading-s->yaw);
    float distance=1.4f*dt+2.f;
    if (dn!=1U || dt<8U || dt>36U || dx*dx+dy*dy>distance*distance ||
        fabsf(da)>.25f*dt+.30f) {
        tc_clear();
        return;
    }
    /* OPS9 nominally 50 Hz. Timestamp jitter does not change its sample period. */
    float period=dt>=12U && dt<=28U ? 20.f : (float)dt;
    float k=1000.f/period;
    float mid=(s->yaw+.5f*da)*TC_RAD_PER_DEG;
    float sn=sinf(mid),cs=cosf(mid);
    float vx=(cs*dx+sn*dy)*k,vy=(cs*dy-sn*dx)*k;
    float rate=k*da;
    /* A quantized heading difference is useful for slip, but one 0.1
     * degree step would be a fictitious 5 deg/s derivative kick. */
    float fraction=0.f;
    s->rate=0.f;
    if (p->yaw_rate_valid && now-p->yaw_rate_ms<=TC_GYRO_AGE_MS &&
        isfinite(p->yaw_rate_dps) && fabsf(p->yaw_rate_dps-rate)<=22.f) {
        s->rate=p->yaw_rate_dps;
        /* Integrate only INSIDE one heading bin. Follow the absolute
         * measurement on large discrepancies, without unbounded drift. */
        if (s->hold && fabsf(s->rate)<5.f) {
            float diff=s->yaw_fraction+period*.001f*s->rate-da;
            fraction=fminf(.05f,fmaxf(-.05f,.84f*diff));
        }
        rate+=.80f*(p->yaw_rate_dps-rate);
    }
    s->yaw_fraction=fraction;
    const float mix=period/(period+14.f);
    s->measured.x+=mix*(vx-s->measured.x);
    s->measured.y+=mix*(vy-s->measured.y);
    s->measured.w+=mix*(rate*(TC_RAD_PER_DEG*TC_ARM_MM)-s->measured.w);
    s->fresh=1U;
    s->x=x; s->y=y; s->yaw=heading; s->sequence=p->sequence; s->stamp=p->last_pose_ms;
    tc_regulate(s->stamp-dt/2U-14U);
}

/* Only external translation requests may get an added local yaw rate.
 * Constrain authority in wheel coordinates, BEFORE differential mixing. */
static float tc_hold(float x,float y,int32_t yaw)
{
    tc_state_t *s=&traction;
    if (!s->seen || s->owner!=TC_EXTERNAL || yaw || (!x && !y)) {
        tc_unlock();
        return 0.f;
    }
    if (!s->hold) {
        if (!s->fresh) return 0.f;
        s->hold_yaw_deg=s->yaw;
        s->hold=1U;
    }
    float e=tc_wrap(s->hold_yaw_deg-s->yaw-s->yaw_fraction);
    float err=copysignf(fmaxf(0.f,fabsf(e)-TC_HOLD_DEADBAND_DEG),e);
    /* Within one encoder step require independent gyro evidence.
     * Once moving, use the smaller tracking band to retain damping. */
    float rate=copysignf(fmaxf(0.f,fabsf(s->rate)-TC_HOLD_TRACK_DPS),s->rate);
    if (fabsf(e)<=.101f && fabsf(s->rate)<=TC_HOLD_RATE_DPS) err=rate=0.f;
    float room=.42f*fabsf(fabsf(x)-fabsf(y));
    if (y!=0.f) room=fminf(room,fmaxf(0.f,SLIDE_WIRE_MAX*SLIDE_NOMINAL*1000.f-
                                       fabsf(x)-fabsf(y)-TC_MM_PER_COUNT));
    float limit=fminf(TC_HOLD_LIMIT_DPS,room/(TC_RAD_PER_DEG*TC_ARM_MM));
    /* Use full gyro damping while drifting away. The delayed return rate
     * would otherwise cancel the steering needed against a sustained bias.
     * No stored correction or timing filter on a stop, turn or unlock. */
    if (err*rate>0.f) rate*=TC_HOLD_RETURN_GAIN;
    float value=TC_HOLD_P*err-TC_HOLD_D*rate;
    s->correction=fminf(limit,fmaxf(-limit,value));
    return s->correction;
}

/* Interpolate to the first zero crossing on a rate-limited ramp. If the
 * whole change fits in a tick, retain the existing one-tick wheel sign
 * interlock without delaying the others' braking.
 * No energy increase on a proportional brake: skip all comfort bounds.
 * An equal-energy change of direction still needs the ellipse. */
static float tc_group_step(int16_t before[4],const int16_t wanted[4],
                           int16_t cap,uint8_t friction)
{
    int16_t delta[4];
    int32_t squared=0;
    int peak=0,accelerating=0;
    float alpha=1.f, crossing=1.f;
    for (unsigned i=0;i<4;i++) {
        int old=before[i], q=wanted[i], d=q-old, ad=d<0 ? -d : d;
        delta[i]=(int16_t)d;
        squared+=q*q-old*old;
        if (!old ? q!=0 : old*d>0) accelerating=1;
        if (ad>peak) peak=ad;
        if (old*q<0) crossing=fminf(crossing,-(float)old/(float)d);
    }
    if (peak>cap) alpha=fminf(alpha,(float)cap/(float)peak);
    /* Even a very large reverse request has a braking half. Keep the
     * normal brake step up to zero. Shape the opposite launch separately. */
    if (friction && accelerating && squared>=0) {
        tc_body_t du=tc_inverse(delta);
        float ax=du.x/(CHASSIS_TASK_PERIOD_MS*TC_AX);
        float ay=du.y/(CHASSIS_TASK_PERIOD_MS*TC_AY);
        float aw=du.w*1000.f/(CHASSIS_TASK_PERIOD_MS*TC_ARM_MM*TC_AW);
        float norm=ax*ax+ay*ay+aw*aw;
        float grip=traction.scale;
        if (traction.owner==TC_EXTERNAL && traction.launch &&
            peak>(int)TC_MIXED_STEP && (fabsf(du.y)>1.f || fabsf(du.w)>1.f))
            alpha=fminf(alpha,(float)TC_MIXED_STEP/(float)peak);
        if (traction.launch && traction.launch<5U) {
            float rise=(fabsf(du.y)<1.f && fabsf(du.w)<1.f) ? .25f : .20f;
            grip*=fminf(1.f,rise*(float)traction.launch);
        }
        if (norm>grip*grip) alpha=fminf(alpha,grip/sqrtf(norm));
    }
    if (alpha<1.f) alpha=fminf(alpha,crossing);
    for (unsigned i=0;i<4;i++) {
        int16_t next=(int16_t)(before[i]+lroundf(alpha*delta[i]));
        before[i]=next*before[i]<0 ? 0 : next;
    }
    return alpha;
}

static void tc_scale_group(int16_t q[4],float factor)
{
    if (factor>=1.f) return;
    for (unsigned i=0;i<4;i++) q[i]=(int16_t)lroundf(q[i]*factor);
}

static void tc_wire_limit(int16_t q[4],int16_t limit)
{
    int peak=0;
    for (unsigned i=0;i<4;i++) {
        int mag=q[i]<0 ? -q[i] : q[i];
        if (mag>peak) peak=mag;
    }
    if (peak>limit) tc_scale_group(q,(float)limit/(float)peak);
}

/* Recovery may not compete with a falling request. Do not bring back
 * stored attenuation after a sensor failure or a new owner. */
static void tc_apply_slip(int16_t q[4])
{
    tc_state_t *s=&traction;
    if (!s->seen) return;
    int16_t peak=0;
    for (unsigned i=0;i<4;i++) {
        int mag=q[i]<0 ? -q[i] : q[i];
        if (mag>peak) peak=(int16_t)mag;
    }
    if (peak<s->last_peak && s->scale>s->applied) s->scale=s->applied;
    s->last_peak=peak;
    s->applied=s->scale;
    tc_scale_group(q,s->scale);
}

#endif
