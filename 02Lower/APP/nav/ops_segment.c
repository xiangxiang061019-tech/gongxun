#include "nav/ops_segment.h"
#include "config/config_app.h"
#include <math.h>

/* ChassisTask advances the setpoint each tick, independently of motor TX. */
#define SERVO_DT (.001f*CHASSIS_TASK_PERIOD_MS)

#define LINE_TJ .220f
#define LINE_JERK_MAX 5.50f
#define TURN_TJ .160f
/* Wire m/s^2 times the fixed ratio gives 0.7250/0.6525 at the mixer. */
#define SLIDE_RISE (.50f*SLIDE_NOMINAL)
#define SLIDE_FALL (.45f*SLIDE_NOMINAL)
#define SLIDE_TJ .160f
#ifndef SEG_ZONE_SOFT_START
#define SEG_ZONE_SOFT_START 1
#endif

static float wrap_rad(float a) { return atan2f(sinf(a), cosf(a)); }
static float bound(float v, float hi) { return fminf(hi, fmaxf(-hi, v)); }
static int valid(segment_vec_t p)
{
    return isfinite(p.x) && isfinite(p.y) && isfinite(p.yaw);
}

static segment_vec_t relative(segment_vec_t p, segment_vec_t origin)
{
    float x = p.x-origin.x, y = p.y-origin.y;
    float c = cosf(origin.yaw), s = sinf(origin.yaw);
    return (segment_vec_t){c*x+s*y, c*y-s*x, wrap_rad(p.yaw-origin.yaw)};
}

int ops_segment_locked(const ops_segment_t *p)
{
    return p->kind==SEG_ARC && fabsf(wrap_rad(p->b.yaw-p->a.yaw))<1e-4f &&
           fabsf(p->sweep)>=.001f;
}

float ops_segment_tangent(const ops_segment_t *p,int end)
{
    float a=atan2f(p->b.y-p->a.y,p->b.x-p->a.x);
    return p->kind==SEG_ARC ? a+(end ? .5f : -.5f)*p->sweep : a;
}

static float trim(float error, float forecast, float kp, float tol, float minimum, float cap)
{
    if (error*forecast <= 0.0f || fabsf(forecast) <= tol) return 0.0f;
    float speed = kp*fabsf(forecast);
    if (fabsf(error) > tol) speed = fmaxf(minimum, speed);
    return copysignf(fminf(speed, cap), forecast);
}

static int quiet(const segment_input_t *in)
{
    return hypotf(in->velocity.x,in->velocity.y) <= .012f && fabsf(in->velocity.yaw) <= .035f &&
           hypotf(in->previous.x,in->previous.y) <= .009f && fabsf(in->previous.yaw) <= .025f;
}

/* Fast map pivots use body rad/s^2. Preserve the uploaded peak and
 * keep the uploaded limit on slow turns and final docking. */
float ops_turn_accel(const segment_state_t *state,const ops_segment_t *path)
{
    if (state->map_profile && state->intermediate &&
        path->peak>2.2f && path->accel>=3.3f) return 5.20f;
    return path->accel;
}

/* Scalar S ramp in m/s or rad/s. Only the segment scheduler owns this
 * state. The wheel allocator, normal servo and heading loop stay downstream.
 * For initial (v,a), the minimum distance to (end,0) is a negative-jerk
 * ramp, an optional constant brake, then a positive-jerk ramp. */
static float stop_distance(float v,float a,float end,float limit,float j)
{
    float dv=fmaxf(0.f,v-end);
    float b2=j*dv+.5f*a*a;
    float b=fminf(limit,sqrtf(b2));
    if (b<1.e-6f) return 0.f;
    float t=fmaxf(0.f,(a+b)/j);
    float hold=fmaxf(0.f,(b2-b*b)/(j*b));
    float tail=b/j;
    float first=v*t+t*t*(.5f*a-j*t/6.f);
    float last=end*tail+b*tail*tail/6.f;
    return first+last+hold*(end+.5f*b*(tail+hold));
}

/* Largest terminal acceleration whose ramp back to zero will still fit
 * in dv. Integrate the linear acceleration over a full 20 ms release. */
static float landing(float dv,float a,float j)
{
    const float step=j*SERVO_DT;
    float area=fmaxf(0.f,dv/SERVO_DT-.5f*a);
    /* The acceleration areas left after this sample form an arithmetic
     * progression. Solve on integer ticks to avoid hunting at cruise. */
    float n=fmaxf(1.f,ceilf(sqrtf(.25f+2.f*area/step)-.5f));
    return area/n+.5f*(n-1.f)*step;
}

static float profile(segment_state_t *st,float left,float peak,float end,
                     float acc,float brake,float time,segment_diag_t *diag)
{
    const float dt=SERVO_DT;
    float v=st->speed, a=st->acceleration;
    float j=acc/time;
    float lo=fmaxf(-brake,a-j*dt);
    float hi=fminf(acc,a+j*dt);
    hi=fmaxf(lo,fminf(hi,landing(peak-v,a,j)));
    if (v>=end) lo=fminf(hi,fmaxf(lo,-landing(v-end,-a,j)));
    /* Test the current held sample plus the complete S brake, including
     * any positive acceleration that must be unwound before braking. */
    float next=v+.5f*dt*(a+hi);
    if (next>end && .5f*dt*(next+end)+stop_distance(next,hi,end,brake,j)>left) {
        diag->limits|=SEG_LIMIT_BRAKE;
        float low=v+.5f*dt*(a+lo);
        if (low>=end && .5f*dt*(low+end)+stop_distance(low,lo,end,brake,j)>=left)
            hi=lo;
        else {
            for (unsigned i=0;i<9U;++i) {
                float m=.5f*(lo+hi);
                float u=v+.5f*dt*(a+m);
                if (u>end && .5f*dt*(u+end)+stop_distance(u,m,end,brake,j)>left) hi=m;
                else lo=m;
            }
            hi=lo;
        }
    }
    st->acceleration=hi;
    st->speed=fminf(peak,fmaxf(0.f,v+.5f*dt*(a+hi)));
    return st->speed;
}

/* Dead reckoning between OPS updates, corrected against measured travel
 * plus pending commands. Bound innovations from delayed or quantized OPS. */
static float remaining(segment_state_t *st,float left,float gain,float band,int stalled)
{
    if (!st->started) {
        st->remaining=left;
        st->started=1U;
    } else {
        st->remaining-=st->speed*SERVO_DT*gain;
        float error=left-st->remaining;
        st->remaining+=error-bound(error,band);
        /* A bounded innovation is useful at speed, but must not make
         * zero an absorbing state while OPS still shows travel to go.
         * Only recover positive debt at low measured speed. left has
         * already accounted for the outstanding drive requests. */
        if (stalled && st->remaining<left) {
            st->remaining=fmaxf(0.f,st->remaining);
            st->remaining+=.35f*(left-st->remaining);
        }
    }
    return fmaxf(0.f,st->remaining/gain);
}

/* Reserve wheel slew for differential corrections on a standing start.
 * The cap affects positive acceleration only. Release it with measured
 * progress, not the scheduled distance or the number of command ticks. */
static float line_rise(const segment_state_t *st,const ops_segment_t *p,
                       const segment_input_t *in,float predicted)
{
    float rise=p->accel;
    if (p->initial>0.f || st->braking) return rise;
    const float driver=CHASSIS_WHEEL_RAMP_RPM_S*CHASSIS_WHEEL_RADIUS_MM*6.28318531f/60000.f;
    float launch=1.f-fminf(1.f,st->progress/.100f);
    rise-=launch*fmaxf(0.f,rise-.70f*driver);
    if (p->kind==SEG_REVERSE) {
        float cross=fmaxf(fabsf(st->cross),fabsf(predicted));
        float load=fminf(1.f,cross/.004f);
        rise=fminf(rise,driver*(.59f-.45f*load));
    }
    float uncertainty=fmaxf(fabsf(st->heading),.155f*fabsf(in->velocity.yaw));
    float stable=st->after_turn && launch>0.f ? .030f : .045f;
    return rise*fmaxf(.55f,fminf(1.f,stable/fmaxf(.001f,uncertainty)));
}

/* A distance counter can bridge a quantized OPS sample, but must not
 * accumulate wheel slip for the length of a road. The forecast already
 * subtracts the pending motor queue. Bound only the innovation per tick,
 * never leave a permanent dead band. Keep a small queue uncertainty
 * reserve and half of the terminal tolerance for turn quantization. */
static float approach_room(segment_state_t *st,float left,int turn)
{
    if (!st->started) {
        st->started=1U;
        st->remaining=left;
    } else {
        float estimate=st->remaining-st->speed*SERVO_DT;
        float innovation=left-estimate;
        st->remaining=estimate+bound(.32f*innovation,turn ? .010f : .004f);
        st->remaining=fminf(left+(turn ? .006f : .002f),st->remaining);
    }
    float reserve=(turn ? .043f : .021f)*st->speed+(turn ? .0035f : 0.f);
    if (st->braking && left<(turn ? .007f : .003f)) return 0.f;
    return fmaxf(0.f,st->remaining-reserve);
}

static float projection(segment_vec_t d, segment_vec_t ab, float length, float k)
{
    if (k != 0.0f) return atan2f(d.x*k, 1.0f-d.y*k)/k;
    return (d.x*ab.x+d.y*ab.y)/length;
}

static float deviation(segment_vec_t d, float s, float k, segment_vec_t ab, float length)
{
    if (k != 0.0f) {
        float t = k*s;
        return cosf(t)*d.y-sinf(t)*d.x+(1.0f-cosf(t))/k;
    }
    return (ab.x*d.y-ab.y*d.x)/length;
}

/* Signed vx makes the same mechanical correction valid in reverse.
 * A small leaky integral absorbs local mismatch without memorising the
 * launch transient after the estimator has caught up. */
static float line_assist(segment_state_t *state,float vx,int fresh_start,const ops_segment_t *path)
{
    float speed=fabsf(vx);
    if (!fresh_start && speed>=.12f && fabsf(state->heading)<=.10f && !state->braking)
        state->heading_int=bound(state->heading_int+
            SERVO_DT*(1.1f*state->heading-.50f*state->heading_int),.045f);
    /* Suppress sub-0.1 RPM integral chatter before total yaw slew. */
    float w_int=state->heading_int-bound(state->heading_int,.002f);
    float drive=vx;
    if (state->profile && path->initial==0.f && path->final==0.f) {
        /* The bounded fit saturates under a speed-independent load.
         * Blend its contribution back to nominal at cruise. */
        if (path->peak<=.35f)
            drive=vx*fminf(6.5f,.80f/fmaxf(.12f,speed)); /* <= .144 rad/s */
        else
            drive*=1.f+1.30f*fmaxf(0.f,1.f-speed/.7f);
    }
    state->yaw_assist=state->yaw_bias_per_m*drive+w_int*fminf(1.f,speed/.25f);
    return state->yaw_assist;
}

/* Preview the tangent of the current chain, never a branch across a
 * crossing. Each axis sees the tangent at its own actuation instant. */
static float preview(const segment_state_t *state,const ops_segment_t *p,
                     float s,float length,float k)
{
    if (s>length && p->final>0.f && state->next) {
        const ops_segment_t *next=state->next;
        float h=ops_segment_tangent(next,0);
        if (ops_segment_locked(next)) {
            float chord=hypotf(next->b.x-next->a.x,next->b.y-next->a.y);
            h+=(s-length)*2.f*sinf(.5f*next->sweep)/chord;
        }
        return h;
    }
    return ops_segment_tangent(p,0)+k*fmaxf(0.f,fminf(s,length));
}

/* Keep |x|+|turn| below the lateral component at the mixer. At very
 * low speed reserve the entire vector for breakaway. A stopped slide
 * must still be able to finish a separate x or yaw alignment. */
static void slide_output(segment_vec_t *cmd,const segment_input_t *in,
                         float heading,float vy,float cap)
{
    const float arm=.001f*(CHASSIS_HALF_LENGTH_MM+CHASSIS_HALF_WIDTH_MM)*.78f;
    float severity=fmaxf(fabsf(heading),.25f*fabsf(in->velocity.yaw));
    float scale=fmaxf(.50f,1.f-5.f*fmaxf(0.f,severity-.025f));
    float y=bound(vy,cap)*scale;
    float used=fabsf(cmd->x)+arm*fabsf(cmd->yaw);
    y=bound(y,cap-fminf(.32f*cap,used));
    float prior=SLIDE_NOMINAL*in->previous.y;
    if (y*prior<0.f) y=0.f;
    if (fabsf(y)>fabsf(prior))
        y=bound(y,fabsf(prior)+SLIDE_RISE*SERVO_DT);
    else if (y*prior>0.f)
        y=prior+bound(y-prior,SLIDE_FALL*SERVO_DT);
    /* Small residuals round to one 0.1 RPM count on all four wheels. */
    if (y!=0.f && fabsf(y)<CHASSIS_WHEEL_MPS_PER_X10)
        y=copysignf(CHASSIS_WHEEL_MPS_PER_X10,y);
    y=bound(y,cap);
    cmd->y=y/SLIDE_NOMINAL;
    if (y!=0.f) {
        float room=fminf(cap-fabsf(y),.48f*fmaxf(0.f,fabsf(y)-.012f));
        if (used>room) {
            cmd->x*=room/used;
            cmd->yaw*=room/used;
        }
    }
}

/* Keep the chassis at p->a.yaw. With unequal delays, lead only the
 * component that needs it. */
static segment_result_t translate(segment_state_t *state,const ops_segment_t *path,
                     const segment_input_t *in,segment_vec_t *cmd,segment_diag_t *diag,
                     float s,float f,float length,float k,segment_vec_t e,segment_vec_t p,int fresh_start)
{
    float gain=state->side_gain>0.f ? state->side_gain : 1.f;
    float left=fmaxf(0.f,length-f);
    int gate=state->intermediate && path->final==0.f;
    /* Preserve tangent continuity on an unprofiled rolling join.
     * Every uploaded slide, including rolling joins, is profiled. */
    int slide=path->kind==SEG_SLIDE && (state->profile || path->initial==0.f);
    float cap=fminf(path->peak,(gate ? SLIDE_EXIT_MAX : SLIDE_WIRE_MAX)*SLIDE_NOMINAL);
    float step=path->accel*SERVO_DT;
    float speed=fminf(path->peak,fmaxf(path->initial,state->speed)+step);
    if (state->speed>0.f) speed=fminf(path->peak,state->speed+step);
    float decel=fminf(1.60f,.86f*path->accel);
    float lead=decel*.025f;
    float end=path->final+lead;
    float brake=sqrtf(end*end+2.f*decel*left)-lead;
    if (path->final==0.f) {
        brake=fminf(brake,(gate ? 12.f : 10.f)*left);
        if (path->kind==SEG_LINE || path->kind==SEG_REVERSE) {
            float reserve=decel*(.180f+.55f*fmaxf(0.f,state->lag_s-.08f));
            brake=fminf(brake,sqrtf(reserve*reserve+2.f*decel*(left+.044f))-reserve);
        }
    }
    if (state->profile || slide) {
        int stalled=state->remaining<.010f && left>.0035f && state->speed<.032f &&
                    hypotf(in->velocity.x,in->velocity.y)<.012f;
        if (slide) {
            /* Same cold/warm and inbound/outbound S curve. Use strong
             * response to brake earlier, never weak response to boost y. */
            float ratio=fmaxf(1.f,gain/SLIDE_NOMINAL);
            /* At startup a full queue can hide several centimetres of
             * motion. Bound its travel until OPS has observed the ramp.
             * This affects braking distance only, never the output divisor. */
            const float strong=2.20f/SLIDE_NOMINAL;
            /* A frozen/prior fit can underprice the queue. The measured
             * speed at cruise is also a lower bound on floor response. */
            ratio=fmaxf(ratio,fminf(strong,fabsf(in->velocity.y)/cap));
            float budget=remaining(state,left,strong,.026f,stalled);
            float trust=fminf(1.f,fmaxf(0.f,(s-.024f)/.026f));
            float room=left/ratio;
            room-=(1.f-trust)*fmaxf(0.f,room-budget);
            /* A yaw excursion can hide the entire identification ramp.
             * Retain extra travel on departure. Docking can release it
             * after 50 mm with a measured lag and a steady heading. */
            if (state->speed>.030f &&
                (fabsf(state->heading)>.04f || fabsf(in->velocity.yaw)>.10f))
                state->braking=1U;
            if (state->braking && state->side_lag>0.f &&
                (gate || trust<1.f || state->side_lag==.095f ||
                 fabsf(state->heading)>.012f || fabsf(in->velocity.yaw)>.045f))
                room=fmaxf(0.f,room-fmaxf(0.f,.160f-state->side_lag)*state->speed);
            float fall=SLIDE_FALL;
            if (gate && !state->braking) {
                float reserve=state->next_kind==SEG_TURN ? .0045f : .0025f;
                room=fmaxf(0.f,room-reserve/ratio);
            }
            if (!gate && path->final==0.f) {
                if (state->side_lag==.095f && gain==SLIDE_NOMINAL)
                    room-=.025f*state->speed;
                /* Short, identified queues have less coasting travel. */
                float quick=fminf(1.f,fmaxf(0.f,(.095f-state->side_lag)/.020f));
                quick*=fminf(1.f,fmaxf(0.f,(1.55f-gain)/.10f));
                room=fmaxf(0.f,room-(.0021f-.0012f*quick)/ratio);
                fall=(.395f+.065f*quick)/(strong+trust*(ratio-strong));
            }
            speed=profile(state,room,cap,fminf(cap,path->final),
                    fminf(path->accel,SLIDE_RISE),fminf(path->accel,fall),SLIDE_TJ,diag);
        } else {
            float room=remaining(state,left,1.f,.006f,stalled);
            float tj=(path->kind==SEG_LINE || path->kind==SEG_REVERSE) ?
                fmaxf(LINE_TJ,path->accel/LINE_JERK_MAX) : .120f;
            speed=profile(state,room,path->peak,path->final,path->accel,path->accel,tj,diag);
        }
    } else if (speed>brake) { speed=brake; diag->limits|=SEG_LIMIT_BRAKE; }
    if (fabsf(state->cross)>.008f) {
        speed=fminf(speed,path->peak*fmaxf(.25f,1.f-48.f*(fabsf(state->cross)-.008f)));
        diag->limits|=SEG_LIMIT_CROSS;
    }
    state->speed=speed;
    float heading=state->heading;
    float body=path->a.yaw-heading;
    float t=preview(state,path,s,length,k)-body;
    float normal_v=cosf(t)*in->velocity.y-sinf(t)*in->velocity.x;
    float outward=state->cross*normal_v>0.f ?
        fminf(1.f,fmaxf(0.f,(fabsf(state->cross)-.002f)/.004f)) : 0.f;
    float target=bound(-(4.0f+.5f*outward)*state->cross-
                       (.065f+.11f*outward)*normal_v,.038f);
    state->normal+=bound(target-state->normal,(.210f+.070f*outward)*SERVO_DT);
    float age=.001f*(in->now_ms-in->sample_ms);
    float tx=age+state->lag_s,ty=age+state->side_lag;
    float sx=s+speed*tx, sy=s+speed*ty;
    float vs=speed;
    if (!state->profile && k!=0.f && path->peak==path->initial && path->final>0.f && path->final<path->peak) {
        /* A confined exit needs a lower speed than the entrance. Use
         * separate points on the same spatial braking law for x and y. */
        float v=sqrtf(fmaxf(path->final*path->final,path->initial*path->initial-
                    2.f*path->accel*fmaxf(0.f,s)));
        float stop=(v-path->final)/path->accel;
        float ux=fminf(stop,tx),uy=fminf(stop,ty);
        sx=s+v*ux-.5f*path->accel*ux*ux+path->final*(tx-ux);
        sy=s+v*uy-.5f*path->accel*uy*uy+path->final*(ty-uy);
        speed=v-path->accel*ux;
        vs=v-path->accel*uy;
    }
    if (path->final>0.f && k==0.f && state->next) {
        /* Integrate the decelerating approach before previewing the next
         * tangent. Using the instantaneous cruise velocity over the whole
         * delay starts a transverse command too early during braking. */
        float remaining=fmaxf(0.f,length-s);
        float arrival=2.f*remaining/(path->final+sqrtf(path->final*path->final+2.f*decel*remaining));
        sx=length+(tx-arrival)*path->final;
        sy=length+(ty-arrival)*path->final;
        if (sy>length) vs=path->final;
    }
    if (!state->profile && path->initial>0.f && k==0.f && path->final==0.f &&
        (path->kind==SEG_LINE || path->kind==SEG_REVERSE)) {
        /* On a slightly oblique exit the slower body axis must also
         * anticipate the rising/falling straight speed. */
        float advance=fmaxf(0.f,ty-tx);
        float ahead=fmaxf(0.f,left-speed*advance);
        float limit=sqrtf(lead*lead+2.f*decel*ahead)-lead;
        float feed=fminf(path->peak,fminf(speed+path->accel*advance,limit));
        vs+=.70f*(feed-speed);
    }
    float hx=preview(state,path,sx,length,k)-body;
    float hy=preview(state,path,sy,length,k)-body;
    float vx=speed*cosf(hx)-state->normal*sinf(hx);
    float vy=vs*sinf(hy)+state->normal*cosf(hy);
    /* At a stopped perpendicular launch the normal controller can build
     * faster than the S ramp. Do not project that into a reverse pulse. */
    if (slide && path->initial==0.f && path->final==0.f)
        vy=vs*sinf(hy)+bound(state->normal*cosf(hy),.15f*vs);
    cmd->yaw=bound(4.4f*heading-.10f*in->velocity.yaw,.18f);
    if (path->final==0.f && left<.010f && (!state->profile || speed<.008f)) {
        state->heading_int=state->yaw_assist=0.f;
        vx=trim(-e.x,-p.x,gate ? 9.f : 6.f,.0017f,.006f,.065f);
        vy=trim(-e.y,-p.y,gate ? 6.f : 9.5f,.0017f,.008f,.080f);
        if (fabsf(e.yaw)<.004f) cmd->yaw=0.f;
    } else if (k==0.f && (path->kind==SEG_LINE || path->kind==SEG_REVERSE)) {
        if (diag->limits&SEG_LIMIT_BRAKE) state->braking=1U;
        cmd->yaw+=line_assist(state,vx,fresh_start,path);
    }
    if (gate && (!slide || left<.010f) && hypotf(vx,vy)<.003f && fabsf(cmd->yaw)<.005f) {
        /* The predicted stop is ahead of the measured gate. Keep the
         * residual bounded until the gate qualifies on an OPS sample. */
        float error=hypotf(e.x,e.y);
        if (error>.0001f) {
            vx=-.004f*e.x/error; vy=-.004f*e.y/error;
        } else {
            vx=.002f*cosf(t); vy=.002f*sinf(t);
        }
    }
    /* Inside a verified gate, a pending slide can already have crossed
     * its nominal target while filtered speed is still unwinding. Do not
     * reverse all four wheels only to turn on the next OPS sample. */
    if (gate && path->kind==SEG_SLIDE && state->next_kind==SEG_TURN &&
        hypotf(e.x,e.y)<=.009f && hypotf(p.x,p.y)<=.009f &&
        in->velocity.y*sinf(t)>.075f && in->previous.y*sinf(t)>0.f && vy*sinf(t)<0.f)
        vy=.003f*sinf(t);
    cmd->x=fabsf(vx)<1e-7f ? 0.f : vx;
    if (slide) {
        /* Bridge the wheel deadband only while both lateral errors still
         * demand motion outside the arrival window and OPS is stationary. */
        if (left<.010f && fabsf(e.y)>.0035f && fabsf(in->velocity.y)<.005f &&
            vy*e.y<0.f && vy*p.y<0.f && fabsf(p.y)>.0017f && fabsf(vy)<.026f)
            vy=copysignf(.026f,vy);
        /* A quantized 3.5 mm lateral error plus a small longitudinal
         * residual is outside the circular window. A single 20 ms trim
         * may vanish before 30 ms wheel sync. Approach at rolling speed
         * only while measured AND predicted travel agree. No gate, no
         * change to the arrival test, and never hold a prior command. */
        if (!gate && path->final==0.f && speed<.008f && left<.010f &&
            fabsf(in->velocity.y)<.003f && fabsf(e.yaw)<.0075f &&
            fabsf(e.x)<.002f && fabsf(e.y)>.003f && fabsf(e.y)<.0045f &&
            hypotf(e.x,e.y)>.0035f && p.y*e.y>0.f && fabsf(p.y)>.0007f &&
            in->previous.y*e.y<=0.f)
            vy=copysignf(.008f,-e.y);
        if (fabsf(heading)>.025f) diag->limits|=SEG_LIMIT_HEADING;
        slide_output(cmd,in,heading,vy,cap);
    } else cmd->y=fabsf(vy)<1e-7f ? 0.f : vy/gain;
    return path->final>0.f && s>=length-.0005f ? SEG_ARRIVED : SEG_TRACKING;
}

/* A rolling, rotating arc has two different preview times. Distance
 * used for speed planning already includes the longitudinal queue.
 * Curvature, however, must be phased against actual OPS progress and
 * the short yaw channel. Never let the x queue advance the segment. */
static float blend(float t)
{
    float u=.5f+.5f*bound(t/.125f,1.f);
    return u;
}

static segment_result_t corner(segment_state_t *st,const ops_segment_t *p,
                               const segment_input_t *in,segment_vec_t *u,segment_diag_t *diag,
                               float s,float length,float k,float v)
{
    const ops_segment_t *arc=k==0.f ? st->next : p;
    float curvature=k;
    if (k==0.f) {
        float chord=hypotf(arc->b.x-arc->a.x,arc->b.y-arc->a.y);
        curvature=2.f*sinf(.5f*arc->sweep)/chord;
    }
    float omega=fabsf(curvature)*arc->peak;
    float sign=copysignf(1.f,curvature);
    /* Low-rate fillets have room to trade forward speed for yaw
     * authority. Keep a reserve for 1.30x floor response and wheel ripple.
     * The higher-rate regime is limited chiefly by the wheel slew. */
    int gentle=omega<1.30f;
    float h=st->heading;
    float age=.001f*(in->now_ms-in->sample_ms);
    /* segment_route owns yaw_lag_s. Its predictor integrates the bias-
     * corrected command for yaw_lag_s + age. Estimate lag first from
     * the entry ramp, then blend in the predictor on steady curvature.
     * normal is free on rotating chains and carries across the entry.
     * No static state survives a new route or a controller reset. */
    float yaw_lag_s=st->normal;
    if (yaw_lag_s<.060f || yaw_lag_s>.145f) yaw_lag_s=.095f;
    float prior=in->previous.yaw-st->yaw_bias_per_m*in->previous.x;
    if (k!=0.f && s<.12f*length && (gentle || s>0.f) && fabsf(prior)>.45f) {
        /* blend spans 250 ms. The command slew caps its slope at 9. */
        float slope=fminf(9.f,4.f*fabsf(k)*p->initial);
        float raw=(fabsf(prior)-fabsf(in->velocity.yaw))/slope-(gentle ? .014f : .019f)-age;
        yaw_lag_s+=0.345f*(fminf(.145f,fmaxf(.060f,raw))-yaw_lag_s);
    }
    if (k!=0.f && s>.30f*length && s<.62f*length && fabsf(prior)>.45f) {
        float angle=wrap_rad(in->predicted.yaw-in->actual.yaw);
        float fit=fminf(.145f,fmaxf(.060f,angle/prior-age));
        yaw_lag_s+=0.0325f*(fit-yaw_lag_s);
    }
    st->normal=yaw_lag_s;
    float lead=yaw_lag_s+age;
    /* Slew the comfort cap both ways. Anticipate the outgoing line's
     * heading envelope over the final 104 ms. Never override braking. */
    int leaving=k!=0.f && s>.70f*length;
    float excess=fmaxf(11.5f*(fabsf(st->cross)-.010f),(gentle ? .985f : 1.6f)*(fabsf(h)-.08f));
    if (leaving) {
        float exit_h=wrap_rad(p->b.yaw-in->predicted.yaw);
        float window=fmaxf(0.f,1.f-(length-s)/(.104f*fmaxf(.03f,v)));
        excess=fmaxf(excess,window*3.24f*(fabsf(exit_h)-(gentle ? .040f : .045f)));
    }
    if (k!=0.f && gentle)
        excess=fmaxf(excess,3.65f*(sign*h+.019f));
    /* At high curvature leave wheel slew for the rotating tangent.
     * This ceiling only applies in the corner preview, never at cruise. */
    float soft=fminf(.06f,fmaxf(0.f,(omega-1.95f)*.20f));
    float target=v*(1.f-fminf(.60f,fmaxf(soft,excess)));
    u->x=fminf(v,in->previous.x+bound(target-in->previous.x,leaving ? .025f : .020f));
    if (target<v) diag->limits|=SEG_LIMIT_CROSS;

    /* Use the slower channel for the distance-to-time conversion.
     * Guard against a load transient while the x queue is draining. */
    float speed=fmaxf(.03f,u->x);
    float rate,fade=0.f,side_extra=0.f;
    if (k==0.f) {
        float v_eff=fminf(u->x,fmaxf(.05f,in->velocity.x));
        float inward=-sign*h;
        float guard=gentle ? (.040f-inward)/.032f : (.045f-inward)/.005f;
        float time=(s-length)/fmaxf(.001f,v_eff);
        rate=curvature*v_eff*blend(time+lead+(gentle ? -.025f : .010f))
             *fminf(1.f,fmaxf(0.f,guard));
    } else {
        float ahead=s/speed+lead;
        float lag=fmaxf(0.f,yaw_lag_s-.090f);
        float reserve=1.04f*fmaxf(0.f,fabsf(k)*p->peak-2.f)*lag;
        /* At moderate curvature the wheel ramp no longer limits yaw.
         * Reserve up to 13.6 ms to empty a delayed turn before rejoin. */
        float moderate=fminf(1.f,fmaxf(0.f,(2.f-fabsf(k)*p->peak)*8.f));
        reserve+=.16f*fmaxf(0.f,yaw_lag_s-.060f)*moderate;
        float error=copysignf(1.f,k)*h;
        float allowance=2.75f*fmaxf(0.f,.122f-yaw_lag_s)*fmaxf(0.f,error-.025f);
        float exit=(length-s)/speed-lead+allowance;
        /* A long longitudinal queue keeps moving after yaw releases.
         * Fade the 5 ms early release over 200..240 ms of measured lag. */
        float queued=fminf(1.f,fmaxf(0.f,(st->lag_s-.20f)*25.f));
        exit+=gentle ? (.267f-1.63f*lag)*error-reserve :
                       (.250f-.60f*lag)*error-.80f*reserve-.005f+.005f*queued;
        /* The delayed velocity remains a separate RK stop hypothesis.
         * At moderate rates start releasing yaw before the tangent, and
         * taper a small outward component as the lateral queue empties.
         * Higher yaw demands have less spare wheel slew. Keep the original
         * high-rate feedback there. Left and right turns share one law. */
        float weight=fminf(1.f,fmaxf(0.f,(1.85f-omega)*10.f));
        /* Reserve lateral authority for a high-gain, slipping floor. */
        weight*=fminf(1.f,fmaxf(0.f,(2.2f-st->side_gain)*4.f));
        float slow=fminf(1.f,fmaxf(0.f,(1.38f-omega)*10.f));
        float start=(length-s)/speed-lead;
        exit-=weight*(.025f+.018f*slow);
        float release=fminf(1.f,fmaxf(0.f,(.270f-start)*10.f))*
                      fminf(1.f,fmaxf(0.f,(start-.020f)*10.f));
        side_extra=copysignf((gentle ? .22f : 1.f)*weight*(.033f+.021f*slow)*release,k);
        rate=k*u->x*blend(ahead)*blend(exit);
        fade=fminf(1.f,s/(.25f*length))*fminf(1.f,fmaxf(0.f,(length-s)/speed-lead-.100f)*10.f);
    }
    float gain=st->side_gain>0.f ? st->side_gain : 1.f;
    float drift=cosf(h)*in->velocity.y-sinf(h)*in->velocity.x;
    float side=st->cross+.055f*drift;
    float normal=bound(-5.53f*side-.032f*drift+(gentle ? 1.41f : 1.5f)*sinf(h)*u->x,.119f);
    /* Feedback only damps a measured excess in the turning direction.
     * Keep the same actuator slew through both tangent transitions. */
    float overspeed=fmaxf(0.f,sign*(in->velocity.yaw-rate));
    float pending=bound(in->previous.yaw-k*u->x,.60f);
    float correction=bound((gentle ? 3.92f : 4.f)*h-(gentle ? .22f : .28f)*sign*overspeed-.067f*fade*pending,.99f);
    float limit=gentle ? .735f*omega : 1.12f*omega+.10f;
    float request=bound(rate+correction,limit);
    /* Start releasing low-rate turns 135 ms earlier. Limit by measured
     * time to the tangent, then empty the last requests monotonically. */
    if (k!=0.f && gentle) {
        float exit=(length-s)/fmaxf(.12f,in->velocity.x)-lead-.135f;
        request=sign*fminf(sign*request,limit*blend(exit));
    }
    if (leaving && (length-s)/speed<lead+(gentle ? .260f : .080f))
        request=sign*fmaxf(0.f,fminf(sign*in->previous.yaw,sign*request));
    u->y=in->previous.y+bound(bound(normal-side_extra,.119f)/gain-in->previous.y,.012f);
    u->yaw=in->previous.yaw+bound(request-in->previous.yaw,.180f);
    return s>=length-.0005f ? SEG_ARRIVED : SEG_TRACKING;
}

segment_result_t ops_segment_step(segment_state_t *state, const ops_segment_t *path,
                                  const segment_input_t *in, segment_vec_t *cmd)
{
    segment_diag_t diag;
    return ops_segment_track(state,path,in,cmd,&diag);
}

segment_result_t ops_segment_track(segment_state_t *state, const ops_segment_t *path,
                                   const segment_input_t *in, segment_vec_t *cmd,
                                   segment_diag_t *diag)
{
    *diag = (segment_diag_t){0};
    *cmd = (segment_vec_t){0};
    if (!in->permitted || (uint32_t)(in->now_ms-in->sample_ms) > 100U) {
        state->settling = 0U;
        state->heading_int=state->yaw_assist=0.f;
        return SEG_INHIBITED;
    }
    if (!valid(in->actual) || !valid(in->predicted) || !valid(in->velocity) ||
        !valid(in->previous) || !valid(path->a) || !valid(path->b) ||
        !isfinite(path->sweep) || !isfinite(path->peak) || !isfinite(path->initial) ||
        !isfinite(path->final) || !isfinite(path->accel) ||
        path->peak <= 0.0f || path->accel <= 0.0f || path->initial < 0.0f ||
        path->final < 0.0f || path->initial > path->peak || path->final > path->peak ||
        (unsigned)path->kind > SEG_ZONE) return SEG_INVALID;

    segment_vec_t ab = relative(path->b,path->a);
    segment_vec_t now = relative(in->actual,path->a), future = relative(in->predicted,path->a);
    segment_vec_t e = relative(in->actual,path->b), p = relative(in->predicted,path->b);
    float turn = path->sweep, angle = fabsf(turn);
    float length = hypotf(ab.x,ab.y), k = 0.0f;
    int locked=ops_segment_locked(path);
    if (angle > 3.14160f || (!locked && fabsf(wrap_rad(ab.yaw-turn)) > .0001f))
        return SEG_INVALID;
    if (path->kind == SEG_TURN) {
        /* The reference pivot has a fixed centre. */
        if (length > .0001f || angle < .001f || path->initial != 0.0f ||
            path->final != 0.0f) return SEG_INVALID;
        length = angle;
    } else {
        if (length < .0001f) return SEG_INVALID;
        if (path->kind == SEG_ARC) {
            if (angle < .001f) return SEG_INVALID;
            length *= angle/(2.0f*sinf(.5f*angle));
            k = turn/length;
            if (locked) {
                segment_vec_t origin=path->a;
                origin.yaw=ops_segment_tangent(path,0);
                segment_vec_t local=relative(in->actual,origin), ahead=relative(in->predicted,origin);
                now.x=local.x; now.y=local.y;
                future.x=ahead.x; future.y=ahead.y;
            } else if (fabsf(ab.x-sinf(turn)/k) > .001f ||
                       fabsf(ab.y-(1.0f-cosf(turn))/k) > .001f) return SEG_INVALID;
        } else if (angle > .0001f) return SEG_INVALID;
        /* A docking slide is perpendicular. A rolling slide may follow
         * any tangent of a fixed-heading arc, including an oblique one. */
        if (path->kind == SEG_SLIDE && path->initial==0.f && path->final==0.f &&
            fabsf(ab.x) > .0001f)
            return SEG_INVALID;
    }
    int fresh_start=!state->seen || (uint32_t)(in->sample_ms-state->last_sample)>60U;
    const int line = path->kind==SEG_LINE || path->kind==SEG_REVERSE;
    if (fresh_start || !line) state->heading_int=state->yaw_assist=0.f;
    if (fresh_start) state->settling = 0U;
    state->last_sample = in->sample_ms;
    state->seen = 1U;
    float s, f;
    if (path->kind == SEG_TURN) {
        float sign = copysignf(1.0f,turn);
        s = state->progress+wrap_rad(sign*now.yaw-state->progress);
        f = s+wrap_rad(sign*future.yaw-s);
        state->cross = hypotf(now.x,now.y);
        diag->predicted_cross = hypotf(future.x,future.y);
        state->heading = wrap_rad(sign*s-now.yaw);
    } else {
        s = projection(now,ab,length,k);
        f = projection(future,ab,length,k);
        state->cross = deviation(now,s,k,ab,length);
        diag->predicted_cross = deviation(future,f,k,ab,length);
        state->heading = wrap_rad((locked ? 0.f : s*k)-now.yaw);
    }
    if (fabsf(state->cross) >= .025f || fabsf(state->heading) > .28f ||
        s < -.08f || s > length+.08f) return SEG_LOST;
    state->progress = fmaxf(0.0f, fminf(s,length));
    float left = fmaxf(0.0f,length-f);
    float vx=0.0f, vy=0.0f, w=0.0f;
    const int gate = state->intermediate && path->final==0.f;
    if (path->final==0.f && (left<.010f || hypotf(e.x,e.y)<=.0035f))
        state->heading_int=state->yaw_assist=0.f;
    const int pivot_out = gate && path->kind==SEG_TURN;
    const int pivot_in = gate && state->next_kind==SEG_TURN;
    if (pivot_out && fabsf(e.yaw)<=.012f && fabsf(p.yaw)<=.012f &&
        fabsf(in->velocity.yaw)<=.070f && fabsf(in->previous.yaw)<=.050f &&
        hypotf(e.x,e.y)<=.014f) return SEG_ARRIVED;
    if (gate && !pivot_out && hypotf(e.x,e.y)<=(pivot_in ? .009f : .006f) &&
        hypotf(in->velocity.x,in->velocity.y)<=.080f) return SEG_ARRIVED;
    float window=(path->kind==SEG_ZONE && state->profile) ? .00325f : .0035f;
    if (!(state->profile && path->kind==SEG_TURN && state->speed>.022f) &&
        !state->intermediate && path->final == 0.0f && hypotf(e.x,e.y) <= window && hypotf(p.x,p.y) <= window &&
        fabsf(e.yaw) <= .0075f && fabsf(p.yaw) <= .0075f) {
        /* The wheels may still be coasting. Hold zero in the arrival
         * window instead of commanding a reversal before rest is observed. */
        if (!quiet(in)) {
            state->settling=0U;
            return SEG_TRACKING;
        }
        if (!state->settling) state->settle_start = in->sample_ms;
        state->settling = 1U;
        return in->sample_ms-state->settle_start >= 100U ? SEG_ARRIVED : SEG_TRACKING;
    }
    state->settling = 0U;
    /* Before starting a long straight from rest, unwind a sizeable
     * heading error first. Use the idle settle timer only before the
     * S-profile starts. Never interrupt translation or a rolling entry. */
    if (line && state->profile && !state->started && path->initial==0.f &&
        path->final==0.f && path->peak>.35f && left>.30f &&
        hypotf(in->velocity.x,in->velocity.y)<.012f &&
        (fresh_start ? (fabsf(state->heading)>.026f && fabsf(in->velocity.yaw)<=.070f)
                     : (uint32_t)(in->sample_ms-state->settle_start)<400U) &&
        fabsf(p.yaw)>.002f && state->heading*p.yaw<0.f) {
        if (fresh_start) state->settle_start=in->sample_ms;
        float prior=fresh_start ? 0.f : in->previous.yaw;
        float target=bound(-9.f*p.yaw,.135f);
        cmd->yaw=prior+bound(target-prior,1.75f*SERVO_DT);
        return SEG_TRACKING;
    }
    /* A stopped handoff from a pivot/line can still carry an opposite
     * wheel sign. Release all four together before the first S sample. */
    if (path->kind==SEG_SLIDE && state->profile && !state->started &&
        path->initial==0.f && (in->previous.x || in->previous.y || in->previous.yaw))
        return SEG_TRACKING;
    const int adjacent = (path->initial>0.f && state->rolling) ||
                         (path->final>0.f && state->next && ops_segment_locked(state->next));
    if (locked || path->kind==SEG_SLIDE || (line && adjacent))
        return translate(state,path,in,cmd,diag,s,f,length,k,e,p,fresh_start);
    int into_arc=state->profile && path->kind==SEG_LINE && path->final>0.f &&
                 state->next && state->next_kind==SEG_ARC && !ops_segment_locked(state->next);
    if (state->profile && path->kind==SEG_ARC && path->initial>0.f && path->final>0.f) {
        float room=remaining(state,left,1.f,.006f,0);
        float v=profile(state,room,path->peak,path->final,path->accel,path->accel,.140f,diag);
        return corner(state,path,in,cmd,diag,s,length,k,v);
    }
    /* Blend by planned speed so line damping survives the trim transition. */
    const float fast = line ? fminf(1.f,fmaxf(0.f,(path->peak-.20f)*5.f)) : 0.f;
    float rate=0.f;
    if (state->profile && path->kind==SEG_TURN) {
        float room=approach_room(state,left,1);
        /* In the terminal window let the profile drain even if the
         * remaining drive falls below the wheel dead zone. */
        float tolerance=gate ? .012f : .0075f;
        if (state->braking && fabsf(e.yaw)<=tolerance && fabsf(p.yaw)<=tolerance)
            room=0.f;
        float limit=ops_turn_accel(state,path);
        rate=profile(state,room,path->peak,0.f,limit,limit,TURN_TJ,diag);
        if (state->acceleration<-.01f) state->braking=1U;
    }
    /* Rebuild the S ramp outside the trim window. A delayed but still
     * moving chassis must first shed its measured forward velocity. */
    int line_tail=line && state->profile && state->started && path->final==0.f &&
                  (state->braking || state->remaining<=0.f);
    int slow_line=line_tail && state->speed<.025f && fabsf(in->velocity.x)<.015f;
    int recover=line_tail && state->speed<.10f && left>=.010f &&
                fabsf(in->velocity.x)<.16f;
    if (path->kind == SEG_ZONE || path->kind == SEG_TURN ||
        (path->final == 0.f && left<.010f &&
         (!state->profile || !line || state->speed<.008f))) {
        vx = trim(-e.x,-p.x,gate ? 11.f : 10.f,.0014f,.013f,gate ? .075f : .065f);
        vy = trim(-e.y,-p.y,gate ? 7.f : 3.6f-1.2f*fast,.0016f,.006f,gate ? .07f : .025f);
        w = trim(-e.yaw,-p.yaw,7.5f-4.1f*fast,.003f,.012f,.12f);
        if (path->kind==SEG_LINE || path->kind==SEG_REVERSE) {
            /* Release each settled axis independently during final docking. */
            if (fabsf(e.x)<=.0022f) vx=0.f;
            if (fabsf(e.y)<=.0022f) vy=0.f;
            if (fabsf(e.yaw)<=.006f) w=0.f;
        }
        if (state->profile && path->kind==SEG_TURN) {
            if (rate>.008f || (!gate && fabsf(in->previous.yaw)>.032f && rate>.001f) ||
                (left>.010f && state->remaining>.003f))
                w=copysignf(rate,turn);
        } else if (path->kind == SEG_TURN && left > .010f) {
            float ramp = fabsf(in->previous.yaw)+path->accel*SERVO_DT;
            float lead = path->accel*(.00012f*CHASSIS_WHEEL_UPDATE_MS);
            float brake = sqrtf(lead*lead+2.0f*path->accel*left)-lead;
            brake = fminf(brake,16.f*left);
            float rate = fminf(path->peak,fminf(brake,ramp));
            if (brake < fminf(path->peak,ramp)) diag->limits |= SEG_LIMIT_BRAKE;
            w = copysignf(rate,turn);
        } else if (path->kind == SEG_ZONE) {
            /* Track the diagonal with one progress variable. Independent
             * axis saturation cuts across the lane when the floor grips. */
            float gain=state->side_gain>0.f ? state->side_gain : 1.35f;
            float tx=ab.x/length, ty=ab.y/length;
            float speed=fminf(path->peak,state->speed+path->accel*SERVO_DT);
            if (gate) {
                /* Excite the side channel gently before trusting the fit. */
                if (s<.042f) speed=fminf(speed,.122f);
                speed=fminf(speed,sqrtf(1.40f*path->accel*left));
            } else {
                /* Inbound only. Start shedding common speed while there is
                 * still space for both the queued drive and the stop sweep. */
                float reserve=.450f+fmaxf(0.f,state->lag_s-.19f);
                speed=fminf(speed,sqrtf(reserve*reserve+1.7f*fmaxf(0.f,length-s-.002f))-reserve);
            }
            if (state->profile) {
                float cap=gate && s<.042f ? fminf(.122f,path->peak) : path->peak;
                int slow_exit=gate && state->started && state->remaining<.030f &&
                    left>=.009f && state->speed<.060f &&
                    hypotf(in->velocity.x,in->velocity.y)<(pivot_in ? .050f : .090f);
                float room=gate ? remaining(state,left,1.035f,.03f,slow_exit) : left;
                float prior_speed=state->speed;
                /* Keep the diagonal, closing limits and the existing brake.
                 * Soften positive acceleration before the cruise plateau. */
                float rise=SEG_ZONE_SOFT_START ? fminf(.50f,path->accel) : path->accel;
                float shaped=profile(state,room,cap,0.f,rise,path->accel,
                                     SEG_ZONE_SOFT_START ? .160f : .120f,diag);
                speed=fminf(speed,shaped);
                /* Nonzero diagonal breakaway, only before the measured AND
                 * forecast gate. Do not add a floor to the inbound envelope. */
                if (slow_exit && length-s>.009f && speed<.018f)
                    speed=fminf(cap,fminf(.018f,prior_speed+.009f));
            }
            state->speed=speed;
            float normal=bound(-4.0f*diag->predicted_cross,.045f);
            vx=speed*tx-normal*ty;
            vy=(speed*ty+normal*tx)/gain;
            if ((left<.009f && (!state->profile || !gate ||
                 (speed<.010f && fabsf(in->velocity.x)<.080f))) ||
                (!state->profile && speed<.002f)) {
                vx=trim(-e.x,-p.x,gate ? 8.f : 4.2f,.0018f,.005f,.045f);
                vy=trim(-e.y,-p.y,gate ? 6.f : 4.f,.0016f,.006f,.045f)/gain;
                /* A non-pivot handoff still needs 6 mm accuracy. Keep the
                 * sign and the zero-crossing veto from each axis trim. */
                if (state->profile && gate && !pivot_in &&
                    hypotf(in->velocity.x,in->velocity.y)<.005f) {
                    float v=hypotf(vx,vy*gain);
                    if (v>0.f && v<.024f) {
                        float scale=fminf(.024f,path->peak)/v;
                        vx*=scale;
                        vy*=scale;
                    }
                }
            }
            if (!gate) {
                /* Axis-wise closing envelopes also apply to the trim branch:
                 * a late side pulse must not be reintroduced by trim's floor. */
                float slip=fmaxf(0.f,fabsf(in->velocity.y)-gain*fabsf(in->previous.y));
                /* The longer closing times only tighten the old envelopes. */
                float longitudinal=.462f+1.15f*fmaxf(0.f,state->lag_s-.19f);
                /* The side fit saturates at 2.5. Reserve more time as it
                 * approaches that limit, before a late wheel pulse arrives. */
                float side_speed=fminf(1.f,fabsf(in->velocity.y)/.040f);
                float lateral=.46f+.65f*fmaxf(0.f,state->side_lag-.17f)
                              +fmaxf(0.f,gain-2.f)*(.40f+.46f*side_speed);
                if (vx*e.x<0.f)
                    vx=bound(vx,fmaxf(0.f,fabsf(e.x)-.00190f)/longitudinal);
                if (vy*e.y<0.f)
                    vy=bound(vy,fmaxf(0.f,fabsf(e.y)-.00025f-.10f*slip)/(lateral*gain));
            }
        }
        if (pivot_out) {
            /* The wheel mixer handles balance during the through pivot. */
            vx=vy=0.f;
            if (left<=.010f && (!state->profile || rate<=.008f)) {
                w=fabsf(p.yaw)<=.012f && fabsf(e.yaw)<=.012f ? 0.f : bound(-6.f*p.yaw,.24f);
                /* While filtered yaw velocity still exceeds the gate, avoid
                 * requesting an unrepresentable sub-0.1 RPM wheel vector.
                 * Keep braking in the current direction until it qualifies. */
                if (fabsf(in->velocity.yaw)>.070f && fabsf(e.yaw)<=.012f &&
                    turn*in->velocity.yaw>0.f && w*copysignf(1.f,turn)<.003f)
                    w=copysignf(.003f,turn);
            }
            /* Outside the 14 mm handoff radius, yaw alone cannot recover.
             * Close just the excess while yaw settles, never park at centre. */
            float radius=hypotf(p.x,p.y);
            if (fabsf(e.yaw)<=.012f && fabsf(in->velocity.yaw)<=.070f &&
                hypotf(e.x,e.y)>.014f && radius>.012f) {
                float scale=fminf(.045f,5.f*(radius-.012f))/radius;
                vx=-p.x*scale;
                vy=-p.y*scale;
            }
        } else if (path->kind == SEG_TURN) {
            /* Use the very same yaw window for arrival and phase selection.
             * A residual angle already in tolerance must not starve x/y trim.
             * Demand rest on a change of axis, not on every angular tick. */
            if ((!state->profile || rate<.018f) && fabsf(e.yaw) <= .0075f && fabsf(p.yaw) <= .0075f) {
                w=0.f;
                vx=vy=0.f;
                if (fabsf(in->velocity.yaw) <= .035f && in->previous.yaw == 0.f &&
                    hypotf(e.x,e.y) > .0035f) {
                    vx=trim(-e.x,-p.x,3.8f,.0016f,.006f,.030f);
                    vy=trim(-e.y,-p.y,3.6f,.0016f,.006f,.025f);
                }
            } else {
                vx=vy=0.f;
                if (!(state->pivot_entry && left>.10f) &&
                    (in->previous.x!=0.f || in->previous.y!=0.f ||
                    (in->previous.yaw==0.f && hypotf(in->velocity.x,in->velocity.y)>.012f)))
                    w=0.f;
            }
        }
        if (state->profile && path->kind==SEG_ZONE && gate && left<.009f) {
            vx=in->previous.x+bound(vx-in->previous.x,.009f);
            vy=in->previous.y+bound(vy-in->previous.y,.007f);
        }
        float c=cosf(p.yaw), sn=sinf(p.yaw);
        cmd->x = c*vx+sn*vy;
        cmd->y = c*vy-sn*vx;
    } else {
        float v;
        if (line && state->profile) {
            /* A continuous tangent uses its legacy nonzero exit model. */
            float room=path->final>0.f ? remaining(state,left,.994f+.018f*(1.f-path->peak),.085f,0)
                                       : approach_room(state,left,0);
            /* Slow reverse docking has little rear clearance. Reserve two
             * extra servo ticks, fading to zero with the request. */
            if (path->kind==SEG_REVERSE && path->peak<=.20f && path->final==0.f)
                room=fmaxf(0.f,room-.040f*state->speed);
            float peak=path->peak;
            if (path->kind==SEG_LINE && path->initial>0.f) {
                /* During lane acquisition the route may cap the issued
                 * command. Plan from that actual request and pending
                 * distance instead of integrating the unclipped speed. */
                if (!fresh_start && in->previous.x+.003f<state->speed) {
                    state->speed=fmaxf(0.f,in->previous.x);
                    /* Honour the lane ceiling immediately. Let landing()
                     * unwind positive acceleration at the normal jerk
                     * instead of clearing it in one tick. */
                    if (state->acceleration>0.f) peak=state->speed;
                }
                state->remaining=left;
                room=fmaxf(0.f,left-.012f*fabsf(in->previous.x));
            }
            float rise=line_rise(state,path,in,diag->predicted_cross);
            /* Only rest-to-rest map straights. Keep rolling arc joins,
             * manual moves and low-speed recovery on their own envelopes. */
            const int shaped=state->map_profile && path->initial==0.f && path->final==0.f &&
                             path->peak>.65f && path->accel>=1.f;
            float brake=gate ? (path->peak<.98f ? 1.040f : 1.075f) : 1.185f;
            if (shaped) brake=gate ? (path->peak<.98f ? 1.055f : 1.095f) : 1.215f;
            /* Longer ramps spend more distance unwinding acceleration.
             * Keep early brake reserve on long, full-speed approaches. */
            if (gate && state->map_profile && path->peak>.65f && path->accel>=1.f) {
                float tail=fmaxf(0.f,1.f-room/.180f);
                if (shaped && path->peak>=.98f)
                    brake-=.021f*fminf(1.f,fmaxf(0.f,(length-.85f)/.10f));
                brake+=tail*fminf(.36f,fmaxf(0.f,path->accel-brake));
            }
            if (!state->map_profile || path->peak<=.65f || path->accel<1.f)
                brake=fminf(brake,path->accel);
            /* Plan the held sample and stop_distance with the same
             * jerk even when line_rise reserves differential authority. */
            float jerk=fminf(path->accel/LINE_TJ,LINE_JERK_MAX);
            float duration=rise/jerk;
            v=profile(state,room,peak,path->final,rise,brake,duration,diag);
            if ((diag->limits&SEG_LIMIT_BRAKE) && state->acceleration<-.01f)
                state->braking=1U;
        } else {
            float step = path->accel*SERVO_DT;
            if (path->kind==SEG_ARC && path->initial<.075f) {
                /* On the confined entrance, build yaw before reaching cruise. */
                step *= .55f+.45f*fminf(1.f,state->progress/.080f);
            }
            if (path->kind == SEG_LINE || path->kind == SEG_REVERSE) {
                /* Reserve part of the driver ramp for differential
                 * correction at launch. Release it by measured progress. */
                float launch=path->initial==0.f ? 1.f-fminf(1.f,state->progress/.080f) : 0.f;
                float driver=CHASSIS_WHEEL_RAMP_RPM_S*CHASSIS_WHEEL_RADIUS_MM*6.28318531f/60000.f;
                float reserve=fmaxf(0.f,path->accel-.70f*driver);
                step-=fast*launch*reserve*SERVO_DT;
                if (path->kind==SEG_REVERSE && fast>0.f) {
                    /* Backing up under load produced a second yaw excursion
                     * just as the heading ramp released. Reserve wheel slew
                     * for recentering until measured AND forecast offset fall.
                     * This caps positive acceleration only. Braking and the
                     * segment's peak speed still use the original envelope. */
                    float headroom=fminf(1.f,fmaxf(fabsf(state->cross),fabsf(diag->predicted_cross))/.004f);
                    float cap=driver*(.59f-.45f*headroom);
                    step-=fast*fmaxf(0.f,step-cap*SERVO_DT);
                }
                /* A turn may be within tolerance but the wheels still have
                 * different residual rates. Preserve yaw authority at launch. */
                float uncertainty = fmaxf(fabsf(state->heading), .155f*fabsf(in->velocity.yaw));
                step *= fmaxf(.65f, fminf(1.0f, .045f/fmaxf(.001f,uncertainty)));
            }
            float rise = fabsf(in->previous.x)+step;
            v = fminf(path->peak,fminf(rise,sqrtf(path->final*path->final+2.0f*path->accel*left)));
            if (path->kind==SEG_ARC) {
                float extra=fmaxf(0.f,state->lag_s-.090f);
                float headroom=path->accel*(.090f+1.90f*extra);
                /* A long outstanding wheel queue must unwind before exit. */
                v=fminf(v,fmaxf(.32f,path->peak-0.50f*extra));
                float end=path->final+headroom;
                v=fminf(v,sqrtf(end*end+2.f*path->accel*left)-headroom);
            }
            if (line) {
                /* left already subtracts integrated pending commands. Do not
                 * borrow distance beyond the gate or charge the same lag twice.
                 * Reserve for lag uncertainty, IPC and the 30 ms observer pole.
                 * Fade the reserve at trim speed so the last cm stays responsive. */
                float decel=fminf(1.28f,.88f*path->accel);
                float measured=fabsf(in->velocity.x);
                float prior=fabsf(in->previous.x);
                float lag=fmaxf(.055f,state->lag_s);
                float lead_s=.065f+fmaxf(0.f,.170f-lag);
                lead_s+=fminf(.035f,fmaxf(0.f,measured-prior-.11f)*.18f);
                float lead=decel*lead_s*fminf(1.f,left/.060f);
                float end=path->final+lead;
                float envelope=sqrtf(end*end+2.f*decel*left)-lead;
                if (path->final==0.f) {
                    if (prior>.12f && (envelope<=prior ||
                        (envelope<prior+.08f && fabsf(state->cross)>.005f &&
                         prior<path->peak-.01f))) state->braking=1U;
                    if (state->braking && prior>.070f) envelope=fminf(envelope,prior);
                }
                v=fminf(v,envelope);
                v = fminf(v,path->final+(gate ? 14.f : 10.f)*left);
            }
            if (v < fminf(rise,path->peak)) diag->limits |= SEG_LIMIT_BRAKE;
        }
        if (into_arc && length-s<.22f)
            return corner(state,path,in,cmd,diag,s,length,0.f,v);
        float direction = path->kind == SEG_REVERSE ? -1.0f : 1.0f;
        float side = diag->predicted_cross;
        float heading = wrap_rad(k*f-future.yaw);
        float lateral_error=fabsf(state->cross);
        float drift = cosf(state->heading)*in->velocity.y-sinf(state->heading)*in->velocity.x;
        if (path->kind==SEG_ARC) {
            /* Reserve wheel travel for correcting a growing slide before
             * the normal component consumes the braking envelope. */
            float excursion=fmaxf(lateral_error,fabsf(side))+.12f*fabsf(drift);
            float cap=path->peak*fmaxf(.40f,fminf(1.f,1.15f-105.f*excursion));
            /* A step in v would also step k*v. Slew this soft limit only,
             * leaving the stop and cross-track limits independent. */
            cap=fmaxf(cap,in->previous.x-.60f*SERVO_DT);
            if (v>cap) { v=cap; diag->limits |= SEG_LIMIT_CROSS; }
        }
        /* Keep lateral correction active throughout. Do not modulate the
         * cruise request at the 5..10 mm ripple seen in the straight logs. */
        float deadband=line ? .010f : .005f;
        if (lateral_error>deadband) {
            float scale=lateral_error<.015f ?
                1.f-.20f*(lateral_error-deadband)/(.015f-deadband) :
                80.f*(.025f-lateral_error);
            float cap=path->peak*scale;
            /* Slew the comfort ceiling only, never undo braking or loss limits. */
            if (line && lateral_error<.015f)
                cap=fmaxf(cap,fabsf(in->previous.x)-.70f*SERVO_DT);
            if (v>cap) { v=cap; diag->limits |= SEG_LIMIT_CROSS; }
        }
        if (fabsf(heading)>.04f) diag->limits |= SEG_LIMIT_HEADING;
        v *= fmaxf(.2f,1.0f-fmaxf(0.0f,fabsf(heading)-.04f)*4.0f);
        vx = direction*v;
        vy = bound(-direction*3.8f*side-.06f*in->velocity.y,.033f);
        if (path->kind==SEG_ARC) {
            /* Blend in extra damping only for a sustained slide. The
             * forecast already accounts for the outstanding wheel ramp. */
            float slip=fminf(1.f,fmaxf(0.f,(lateral_error-.002f)/.003f));
            float outward=(s>.03f && s<.19f && state->cross*drift>0.f) ?
                fminf(1.f,fmaxf(0.f,(fabsf(drift)-.008f)/.012f)) : 0.f;
            vy = bound(-(5.6f+1.4f*slip)*side-(.22f+.16f*slip+0.50f*outward)*drift,.045f+0.010f*outward);
        }
        /* Slew only the lateral feedback. Keep tangent and curvature
         * feedforward independent of transverse OPS quantization. */
        /* Project the previous body request back onto the path. Reusing
         * body y would add vx*sin(heading) again on every servo update. */
        float c=cosf(heading), sn=sinf(heading);
        float normal=fresh_start ? 0.f : c*in->previous.y-sn*in->previous.x;
        if (fast>0.f) {
            /* Dampen in the line frame. On reverse, only the geometric
             * cross error changes sign. Velocity already has a body sign.
             * Use the measured error with a bounded pending-command term
             * instead of differentiating the forecast a second time. */
            float side_gain=state->side_gain>0.f ? state->side_gain : 1.f;
            float lateral=(-4.4f*(direction*state->cross+state->side_lag*normal*side_gain)
                           -.07f*drift)/side_gain;
            /* Dampen the side kick from a lagging wheel on the first
             * reverse decimetre. Fade the extra feedback on slow floors.
             * The launch acceleration cap still uses both measured and
             * predicted errors. Do not increase the side slew or limit. */
            if (state->after_turn && path->kind==SEG_REVERSE && s<.10f) {
                float mix=fminf(1.f,fmaxf(0.f,(.080f-state->side_lag)/.040f));
                float ahead=direction*state->cross+state->side_lag*normal*side_gain;
                lateral-=mix*(6.f*ahead+.65f*drift)/side_gain;
            }
            vy+=fast*(bound(lateral,.033f)-vy);
        }
        vy = bound(normal+bound(vy-normal,(k!=0.f ? .60f : .40f)*SERVO_DT),k!=0.f ? 0.055f : .033f);
        /* Smooth only the feedback residual. A tangent change must not
         * smear the feed-forward yaw rate into the next straight. */
        float correction=5.0f*heading-.08f*(in->velocity.yaw-k*in->velocity.x);
        float prior=fresh_start ? 0.f : in->previous.yaw-k*(c*in->previous.x+sn*in->previous.y);
        if (line && !fresh_start) prior-=state->yaw_assist;
        if (line && (path->initial>0.f || path->final>0.f)) {
            float kp=state->map_profile && path->peak>.65f ? 6.8f : 6.f;
            float damped=kp*(state->heading-.065f*prior)-.16f*in->velocity.yaw;
            correction+=fast*(damped-correction);
        } else if (line) {
            /* Forecast includes the queued wheel requests less learned
             * mechanical bias. Dampen the measured rate without charging
             * that whole queue twice. No launch gain discontinuity. */
            float ahead=.30f*state->heading+.70f*heading;
            correction=bound(4.95f*ahead-.42f*in->velocity.yaw,.215f);
        }
        /* At fast rolling handoffs, clear the spin still in the wheels
         * using the same yaw slew as the arc. Preserve the R5 profile
         * on all rest starts and the independent lane veto. */
        int rolling_exit=state->profile && path->kind==SEG_LINE && path->initial>=.30f && s<.150f;
        if (rolling_exit) {
            correction+=4.0f*(state->heading-.08f*prior);
            vx=fminf(vx,in->previous.x+.030f);
        }
        w=k*v+prior+bound(.65f*(correction-prior),rolling_exit ? 0.18f : 4.5f*SERVO_DT);
        if (line && k==0.f) w+=line_assist(state,vx,fresh_start,path);
        if (state->profile && path->kind==SEG_LINE && path->initial>0.f)
            w=in->previous.yaw+bound(w-in->previous.yaw,.180f);
        cmd->x = c*vx-sn*vy;
        /* Blend the outgoing tangent into the line. Slow turns can exit
         * well below the nominal tangent speed. Do not reapply the full
         * nominal speed at the boundary. Brake and lane vetoes still win. */
        int slow_tangent=state->profile && path->kind==SEG_LINE && path->initial>0.f &&
            path->initial<.30f && s<.060f && lateral_error<.005f && fabsf(heading)<.16f;
        if (slow_tangent && fresh_start)
            cmd->x=fminf(cmd->x,in->previous.x+.020f);
        if ((slow_tangent || (rolling_exit && fresh_start && s<.020f &&
            lateral_error<.010f && fabsf(heading)<.10f)) && !state->braking &&
            in->previous.x<=state->speed+.003f)
            cmd->x=fmaxf(cmd->x,in->previous.x-1.60f*SERVO_DT);
        cmd->y = sn*vx+c*vy;
    }
    /* The actual junction, not a predicted overshoot, authorizes transition.
     * Until then request bounded progress towards the gate instead of a
     * zero-speed parking cycle. Never coast through a recovery/abort. */
    if (state->profile && path->kind==SEG_TURN && state->braking &&
        rate<.095f && fabsf(in->velocity.yaw)<.020f && fabsf(e.yaw)>(gate ? .012f : .0075f) &&
        p.yaw*e.yaw>0.f && fabsf(p.yaw)>.003f && !vx && !vy &&
        !in->previous.x && !in->previous.y && hypotf(in->velocity.x,in->velocity.y)<=.012f) {
        /* 0.105 rad/s gives >3 RPM even at 60% response. Preserve the
         * per-tick slew and the existing handoff from translation. */
        w=in->previous.yaw+bound(copysignf(.105f,-p.yaw)-in->previous.yaw,.018f);
    } else if (state->profile && path->kind==SEG_TURN && rate<=.008f && state->braking)
        w=in->previous.yaw+bound(w-in->previous.yaw,.018f);
    if (state->profile && pivot_out && fabsf(e.yaw)<=.012f && rate<.030f &&
        fabsf(in->velocity.yaw)>.070f)
        w=copysignf(fmaxf(rate,.003f),turn);
    if (state->profile && pivot_out && fabsf(w)<.003f && turn*in->velocity.yaw>0.f)
        w=copysignf(.003f,turn);
    /* A small, valid first S sample is not a stalled pivot approach. */
    if (pivot_in && !(line && state->profile && !line_tail && cmd->x!=0.f) &&
        hypotf(cmd->x,cmd->y)<.002f && fabsf(w)<.005f) {
        float residual=hypotf(e.x,e.y);
        if (residual>.0005f) {
            float scale=fminf(.016f,4.f*residual)/residual;
            float c=cosf(e.yaw),sn=sinf(e.yaw);
            cmd->x=-scale*(c*e.x+sn*e.y);
            cmd->y=-scale*(c*e.y-sn*e.x);
        }
    }
    if (line_tail && state->speed<.009f && fabsf(in->previous.x)<.050f) {
        float cap=recover ? .050f : gate ? .010f : .025f;
        /* A repeated sub-breakaway trim under load can be mistaken for
         * pending travel. Do not push through a predicted crossing. */
        int stuck_trim=!gate && fabsf(in->velocity.x)<.004f &&
                       fabsf(in->previous.x)<.022f && fabsf(cmd->x-in->previous.x)<.0008f;
        if (slow_line && (gate || stuck_trim) && fabsf(e.x)>(gate ? .006f : .0035f) &&
            fabsf(p.x)>.0014f && p.x*e.x>0.f) {
            if (gate) cap=.050f;
            cmd->x=copysignf(fmaxf(.024f,fabsf(cmd->x)),-p.x);
        }
        cmd->x=bound(cmd->x,cap);
        cmd->x=in->previous.x+bound(cmd->x-in->previous.x,.009f);
        if (gate && fabsf(cmd->x)<.002f)
            cmd->x=copysignf(.002f,-e.x);
        if (gate && fabsf(e.x)<.009f && fabsf(in->velocity.x)>.08f && cmd->x*in->previous.x<0.f)
            cmd->x=copysignf(.002f,in->previous.x);
    }
    /* Under sustained slip the longer ramp can dwell below breakaway
     * before trim. Only bridge that gap when both OPS and the pending
     * path still require travel, never after a predicted crossing. */
    if (slow_line && fabsf(e.x)>(gate ? .006f : .0035f) && fabsf(p.x)>.002f &&
        p.x*e.x>0.f && fabsf(in->velocity.x)<.004f && cmd->x*p.x<0.f &&
        fabsf(cmd->x)<.023f && fabsf(in->previous.x)<.023f) {
        float push=copysignf(fminf(.024f,path->peak),-p.x);
        cmd->x=in->previous.x+bound(push-in->previous.x,.009f);
    }
    if (line_tail && !gate && fabsf(in->previous.x)<.05f) {
        /* Limit renewed drive while the wheels are still coasting. */
        if (fabsf(in->velocity.x)>.075f && fabsf(cmd->x)>fabsf(in->previous.x))
            cmd->x=in->previous.x+bound(cmd->x-in->previous.x,.006f);
    }
    /* Cross-track feedback is resolved into body axes after the scalar
     * limiter. Cap its small projection on x without delaying y or yaw. */
    if (state->profile && line) cmd->x=bound(cmd->x,path->peak);
    if (state->profile && path->kind==SEG_TURN) w=bound(w,path->peak);
    if (line && state->profile && path->initial==0.f && path->final==0.f) {
        /* A measured, persistent yaw load can outlast proportional
         * feed-forward near standstill. Only reinforce a matching error
         * during the final ramp, and release with the translation. */
        if (state->braking && path->peak>.35f && fabsf(cmd->x)>.001f &&
            state->heading*state->yaw_bias_per_m*cmd->x>0.f) {
            float fade=fmaxf(0.f,1.f-fabsf(cmd->x)/.25f);
            w+=fade*bound(3.8f*state->heading,.085f);
        }
        float last=fresh_start ? 0.f : bound(in->previous.yaw,.32f);
        w=last+bound(bound(w,.32f)-last,1.75f*SERVO_DT);
    }
    cmd->yaw=w;
    return path->final > 0.0f && left <= .001f ? SEG_ARRIVED : SEG_TRACKING;
}
