/* The route buffer, frame transform, observer and servo belong to ChassisTask.
 * Wire floats are little-endian IEEE-754 binary32, decoded without unaligned loads. */
#include "nav/segment_route.h"
#include "nav/nav_track.h"
#include "rk/rk_protocol.h"
#include "config/config_app.h"
#include <math.h>
#include <string.h>

#define RAD_PER_DEG 0.01745329252f
#define MAX_SAMPLE_MS 100U
#define UPLOAD_MS 1500U

typedef struct {
    float tx, ty, angle;
    float x_sign, y_sign, yaw_sign, yaw_offset, ox, oy;
    float lateral, rotation, max_x, max_y, max_w;
} map_config_t;

typedef struct {
    uint32_t start, improved, since;
    uint8_t n, head, aligned, released;
    struct { uint32_t ms; float error; } history[18];
} lane_t;

#define HISTORY 24U /* 480 ms: 310 ms lateral + 100 ms age + interpolation. */
#define DELAYS 16U
typedef struct {
    float filtered, uu, uv;
} response_fit_t;

typedef struct {
    float gain, lag, vv, slip;
    response_fit_t fit[DELAYS];
    uint32_t stamp;
} side_model_t;

static struct {
    ops_segment_t part[ROUTE_CAPACITY];
    route_report_t status;
    segment_state_t tracking;
    map_config_t frame;
    lane_t lane;
    uint32_t timeout, started, last_packet, generation, sample, sample_n;
    /* Filtered drive delay, identified during the acceleration ramp. */
    float lag_s, yaw_lag_s, yaw_bias_per_m, yaw_fit;
    segment_vec_t history[HISTORY];
    side_model_t side;
    uint8_t head;
    uint16_t crc;
    uint8_t received, observed, finishing, wheel_mismatch;
} route;

static float wrap(float a) { return atan2f(sinf(a), cosf(a)); }
static float clamp(float a,float cap) { return fmaxf(-cap,fminf(cap,a)); }
static float read_float(const uint8_t *p)
{
    uint32_t bits=rk_protocol_read_u32(p);
    float f;
    memcpy(&f,&bits,sizeof(f));
    return f;
}

static void send_float(uint8_t *p,float value)
{
    uint32_t bits;
    memcpy(&bits,&value,sizeof(bits));
    rk_protocol_write_u32(p,bits);
}

static segment_vec_t vector(const uint8_t *p)
{
    return (segment_vec_t){read_float(p),read_float(p+4),read_float(p+8)};
}

static void send_vec(uint8_t *p,segment_vec_t v)
{
    send_float(p,v.x);
    send_float(p+4,v.y);
    send_float(p+8,v.yaw);
}

void segment_route_encode(const route_report_t *r,uint8_t *p)
{
    rk_protocol_write_u32(p,r->token);
    rk_protocol_write_u32(p+4,r->tick);
    p[8]=r->state; p[9]=r->error; p[10]=r->index; p[11]=r->count;
    send_float(p+12,r->progress);
    send_float(p+16,r->cross);
    send_float(p+20,r->heading);
    send_vec(p+24,r->pose);
    send_vec(p+36,r->velocity);
    send_vec(p+48,r->command);
    send_float(p+60,r->diag.predicted_cross);
    rk_protocol_write_u16(p+64,r->diag.limits);
    rk_protocol_write_u16(p+66,r->ops_age_ms);
}

void segment_route_snapshot(route_report_t *report) { *report=route.status; }

/* ChassisTask reports the quality of the most recent wheel samples.
 * Keep the observer independent of the bus and its polling schedule. */
void segment_route_wheel_mismatch(uint8_t mismatch)
{
    route.wheel_mismatch=mismatch;
}

uint8_t segment_route_busy(void)
{
    return route.status.state==NAV_RECEIVING || route.status.state==NAV_READY ||
           route.status.state==NAV_RUNNING;
}

void segment_route_cancel(uint8_t error)
{
    if (!segment_route_busy()) return;
    route.status.state=error ? NAV_ERROR : NAV_STOPPED;
    route.status.error=error;
    route.status.command=(segment_vec_t){0};
    route.tracking=(segment_state_t){0};
}

static uint8_t reject(uint8_t error)
{
    segment_route_cancel(error);
    return error;
}

static uint8_t begin(const uint8_t *p,uint16_t size,uint32_t token,uint32_t now)
{
    if (segment_route_busy() || token==route.status.token) return NAV_BUSY;
    if (size!=66U || p[4]!=ROUTE_VERSION || !p[5] || p[5]>ROUTE_CAPACITY)
        return NAV_BAD_PACKET;
    uint32_t timeout=rk_protocol_read_u32(p+6);
    if (timeout<100U || timeout>600000U) return NAV_BAD_PACKET;
    float v[14];
    for (unsigned i=0; i<14; i++) {
        v[i]=read_float(p+10+4*i);
        if (!isfinite(v[i]) || fabsf(v[i])>20.0f) return NAV_BAD_PACKET;
    }
    /* The motor inverse kinematics already accounts for electrical signs.
     * Only the existing base command gains may be applied here. */
    if (fabsf(v[3])!=1.f || fabsf(v[4])!=1.f || fabsf(v[5])!=1.f ||
        v[9]!=-1.45f || v[10]!=.78f || v[11]<=0 || v[11]>1.f ||
        v[12]<=0 || v[12]>.50f || v[13]<=0 || v[13]>3.20f) return NAV_BAD_PACKET;
    /* Reuse only a recent, completed leg in the same OPS generation. */
    float gain=1.45f, lag=.095f, drive=.150f, yaw_lag=.060f;
    float bias=0.f;
    uint32_t generation=route.generation;
    if (route.status.state==NAV_DONE && now-route.sample<30000U) {
        bias=route.yaw_bias_per_m;
        drive=route.lag_s;
        yaw_lag=route.yaw_lag_s;
        gain=route.side.gain;
        lag=route.side.lag;
    }
    memset(&route,0,sizeof(route));
    route.generation=generation;
    route.side.gain=gain; route.side.lag=lag;
    route.frame=(map_config_t){v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],
                               v[9],v[10],v[11],v[12],v[13]};
    route.yaw_fit=route.yaw_bias_per_m=bias;
    route.lag_s=drive;
    route.yaw_lag_s=yaw_lag;
    route.status.token=token;
    route.status.count=p[5];
    route.timeout=timeout;
    route.last_packet=now;
    route.crc=rk_protocol_crc16(p,size);
    route.status.state=NAV_RECEIVING;
    return NAV_OK;
}

static uint8_t append(const uint8_t *p,uint16_t len)
{
    if (len!=50U || p[5]>SEG_ZONE) return reject(NAV_BAD_PACKET);
    if (route.status.state!=NAV_RECEIVING || route.received>=route.status.count ||
        p[4]!=route.received) return reject(NAV_BAD_ORDER);
    for (unsigned j=6;j<50;j+=4) {
        float v=read_float(p+j);
        if (!isfinite(v) || fabsf(v)>10.f) return reject(NAV_BAD_PACKET);
    }
    ops_segment_t part={(segment_kind_t)p[5],vector(p+6),vector(p+18),
        read_float(p+30),read_float(p+34),read_float(p+38),read_float(p+42),read_float(p+46)};
    if (part.peak>(part.kind==SEG_TURN ? 3.20f : 1.f) ||
        part.accel>(part.kind==SEG_TURN ? 6.f : 2.f)) return reject(NAV_BAD_PACKET);
    if (part.kind==SEG_LINE || part.kind==SEG_REVERSE) {
        float dx=part.b.x-part.a.x, dy=part.b.y-part.a.y;
        float c=cosf(part.a.yaw), s=sinf(part.a.yaw);
        if (fabsf(c*dy-s*dx)>.0005f+((part.initial>0.f || part.final>0.f) ? .12f*fabsf(c*dx+s*dy) : 0.f) || (c*dx+s*dy)*(part.kind==SEG_REVERSE?-1.f:1.f)<=0)
            return reject(NAV_BAD_PACKET);
    }
    if (part.kind==SEG_SLIDE && part.peak>route.frame.max_y+.0001f)
        return reject(NAV_BAD_PACKET);
    if (part.kind==SEG_ZONE && (hypotf(part.b.x-part.a.x,part.b.y-part.a.y)>.20f ||
                                 part.final!=0.f)) return reject(NAV_BAD_PACKET);
    if (route.received) {
        const ops_segment_t *prior=&route.part[route.received-1U];
        if (hypotf(prior->b.x-part.a.x,prior->b.y-part.a.y)>.0005f ||
            fabsf(wrap(prior->b.yaw-part.a.yaw))>.0001f ||
            (part.initial>0.f && fabsf(wrap(ops_segment_tangent(prior,1)-
                          ops_segment_tangent(&part,0)))>.125f) ||
            fabsf(prior->final-part.initial)>.0001f) return reject(NAV_BAD_ORDER);
    } else if (part.initial!=0.f) return reject(NAV_BAD_ORDER);
    /* Share geometric checks with the servo. Never run a partially checked leg. */
    segment_input_t sample={.actual=part.a,.predicted=part.a,.permitted=1};
    segment_state_t state={0};
    segment_vec_t ignored;
    if (ops_segment_step(&state,&part,&sample,&ignored)>=SEG_INVALID)
        return reject(NAV_BAD_PACKET);
    route.crc=rk_protocol_crc16_update(route.crc,p,len);
    route.part[route.received++]=part;
    return NAV_OK;
}

uint8_t segment_route_command(uint8_t op,const uint8_t *p,uint16_t len,
                              uint32_t received,uint8_t stationary)
{
    if (len<4) return NAV_BAD_PACKET;
    uint32_t token=rk_protocol_read_u32(p);
    if (!token) return NAV_BAD_ID;
    if (op==ROUTE_BEGIN)
        return stationary ? begin(p,len,token,received) : NAV_INHIBITED;
    if (token!=route.status.token || !segment_route_busy()) return NAV_BAD_ID;
    if (op==ROUTE_PART) return append(p,len);
    if (op==ROUTE_COMMIT) {
        if (len!=6U || route.status.state!=NAV_RECEIVING ||
            route.received!=route.status.count || route.part[route.received-1].final!=0.f)
            return reject(NAV_BAD_ORDER);
        if (rk_protocol_read_u16(p+4)!=route.crc) return reject(NAV_BAD_CRC);
        route.status.state=NAV_READY;
        route.last_packet=received;
        return NAV_OK;
    }
    if (len!=4U) return reject(NAV_BAD_PACKET);
    if (op==ROUTE_PULSE) {
        if (route.status.state==NAV_RUNNING) {
            if (received-route.last_packet>RK_LINK_TIMEOUT_MS) return reject(NAV_TIMED_OUT);
            route.last_packet=received;
        }
        return NAV_OK;
    }
    if (op!=ROUTE_START || route.status.state!=NAV_READY) return reject(NAV_BAD_ORDER);
    if (!stationary || !route.observed || received-route.last_packet>UPLOAD_MS)
        return reject(NAV_INHIBITED);
    segment_vec_t start=route.part[0].a, actual=route.status.pose;
    if (hypotf(start.x-actual.x,start.y-actual.y) >= .025f ||
        fabsf(wrap(start.yaw-actual.yaw))>.28f) return reject(NAV_NOT_AT_START);
    route.started=route.last_packet=received;
    route.status.state=NAV_RUNNING;
    return NAV_OK;
}

/* OPS9 N increments per 20 ms acquisition. DMA arrival still owns freshness.
 * A reset is handled by ops_link generation, unsigned subtraction handles wrap. */
static uint32_t derivative_ms(uint32_t wall_ms, uint32_t delta_n)
{
    if (delta_n >= 1U && delta_n <= 5U) {
        uint32_t dt=20U*delta_n;
        if (wall_ms+15U>=dt && wall_ms<=dt+15U) return dt;
    }
    return wall_ms;
}

static uint8_t observe(const ops_pose_t *ops,uint32_t now)
{
    if (!ops->valid || !ops->ready || now-ops->last_pose_ms>MAX_SAMPLE_MS ||
        !isfinite(ops->raw_x_mm) || !isfinite(ops->raw_y_mm) || !isfinite(ops->yaw_deg))
        return NAV_WAIT_POSE;
    if (route.generation!=ops->generation) {
        route.yaw_fit=route.yaw_bias_per_m=0.f;
        if (route.observed) return NAV_WAIT_POSE;
        route.lag_s=.150f;
        route.yaw_lag_s=.060f;
        route.side.gain=1.45f;
        route.side.lag=.095f;
    }
    uint32_t wall_age=ops->last_pose_ms-route.sample;
    if (route.observed && !wall_age) return NAV_OK;
    const map_config_t *m=&route.frame;
    float x=m->ox + m->y_sign*ops->raw_y_mm*.001f;
    float y=m->oy - m->x_sign*ops->raw_x_mm*.001f;
    float c=cosf(m->angle),s=sinf(m->angle);
    segment_vec_t pose={m->tx+c*x-s*y,m->ty+s*x+c*y,
        wrap(m->angle+m->yaw_offset+m->yaw_sign*ops->yaw_deg*RAD_PER_DEG)};
    if (route.observed) {
        segment_vec_t prev=route.status.pose;
        float dx=pose.x-prev.x,dy=pose.y-prev.y,da=wrap(pose.yaw-prev.yaw);
        if (wall_age>MAX_SAMPLE_MS) return NAV_TRACK_LOST;
        uint32_t age=derivative_ms(wall_age,ops->sequence-route.sample_n);
        if (hypotf(dx,dy)>fmaxf(.07f,.00135f*age+.012f) || fabsf(da)>.28f)
            return NAV_TRACK_LOST;
        c=cosf(prev.yaw+.5f*da); s=sinf(prev.yaw+.5f*da);
        float rate=1000.f/(float)age;
        segment_vec_t *v=&route.status.velocity;
        float alpha=(float)age/(30.f+(float)age);
        v->x+=alpha*((c*dx+s*dy)*rate-v->x);
        v->y+=alpha*((c*dy-s*dx)*rate-v->y);
        v->yaw+=alpha*(da*rate-v->yaw);
    }
    route.status.pose=pose;
    route.observed=1;
    route.sample=ops->last_pose_ms;
    route.sample_n=ops->sequence;
    route.generation=ops->generation;
    return NAV_OK;
}

/* Match the filtered OPS lateral velocity to the response from previously
 * issued ROS-space requests. Each candidate uses the same observer pole.
 * 16 bounded fits cover 0..300 ms, including the motor bus. No UART work
 * and no simulator parameters enter the controller. */
static void identify_side(const route_report_t *r, const ops_segment_t *part)
{
    side_model_t *m=&route.side;
    uint32_t dt=route.sample-m->stamp;
    if (!dt) return;
    m->stamp=route.sample;
    if (dt>100U || part->kind==SEG_TURN) return;
    int frozen=fabsf(r->velocity.yaw)>.10f || fabsf(route.tracking.heading)>.04f ||
               route.wheel_mismatch;
    float measured=r->velocity.y;
    /* Only compare after a full delay window of sustained drive. A weak
     * OPS response on a plateau is slip, not a smaller transmission ratio. */
    if (part->kind==SEG_SLIDE && fabsf(r->command.y)>.035f) {
        unsigned i=(route.head+DELAYS-1U)%HISTORY;
        float prior=route.history[i].y;
        if (fabsf(prior-r->command.y)<.004f &&
            measured*copysignf(1.f,prior)<.90f*fabsf(prior)) frozen=1;
    }
    float alpha=(float)dt/(30.f+(float)dt);
    float best=0.f, gain=m->gain, lag=m->lag;
    float decay=.945f;
    if (!frozen) m->vv=decay*m->vv+measured*measured;
    for (unsigned j=0;j<DELAYS;++j) {
        response_fit_t *p=&m->fit[j];
        unsigned i=(route.head+j+(r->ops_age_ms+10U)/20U)%HISTORY;
        float u=route.history[i].y;
        if (dt>30U) u=.5f*(u+route.history[(i+1U)%HISTORY].y);
        p->filtered+=alpha*(u-p->filtered);
        /* Keep the phase of the request history through a freeze. Stale
         * filter taps would bias the first fit after a yaw disturbance. */
        if (frozen) continue;
        p->uu=decay*p->uu+p->filtered*p->filtered;
        p->uv=decay*p->uv+p->filtered*measured;
        if (p->uu<.0001f || p->uv<=0.f) continue;
        float k=fmaxf(1.25f,fminf(2.20f,p->uv/p->uu));
        float score=k*(2.f*p->uv-k*p->uu);
        if (score>best) {
            best=score; gain=k; lag=.020f*j+.010f;
        }
    }
    if (frozen) return;
    if (ops_segment_locked(part)) {
        /* Freeze identification through a changing tangent. Match OPS
         * against the same filtered request history used to identify the
         * floor. A sustained innovation is a disturbance, not new grip. */
        float delay=fmaxf(0.f,(m->lag-.010f)*50.f);
        unsigned j=(unsigned)fminf((float)(DELAYS-1U),delay);
        float predicted=m->fit[j].filtered;
        if (j+1U<DELAYS) predicted+=(delay-j)*(m->fit[j+1].filtered-predicted);
        float residual=measured-m->gain*predicted;
        m->slip+=alpha*(clamp(residual,.048f)-m->slip);
    } else {
        m->slip=0.f;
    }
    if (!ops_segment_locked(part) && m->vv>.008f && best>.94f*m->vv && fabsf(measured)>.035f) {
        m->gain+=.30f*clamp(gain-m->gain,.45f);
        /* Avoid drift of the delay estimate during uniform motion. */
        if (fabsf(r->command.y*m->gain-measured)>.018f || m->vv<.09f)
            m->lag+=.32f*(lag-m->lag);
    }
}

/* history[head] was sent one servo tick ago. Reject any window that
 * reaches back into a pivot, a stationary period or the other direction. */
static int delayed_yaw(float lag,float vx,float *yaw)
{
    float offset=fmaxf(0.f,lag*50.f-1.f);
    unsigned i=(unsigned)offset;
    if (i+1U>=HISTORY) return 0;
    segment_vec_t a=route.history[(route.head+i)%HISTORY];
    segment_vec_t b=route.history[(route.head+i+1U)%HISTORY];
    if (a.x*vx<=0.f || b.x*vx<=0.f) return 0;
    *yaw=a.yaw+(offset-i)*(b.yaw-a.yaw);
    return 1;
}

static void identify_yaw(const ops_segment_t *part,uint32_t dt)
{
    const route_report_t *r=&route.status;
    float vx=r->velocity.x;
    int rest_line=route.tracking.profile && part->initial==0.f && part->final==0.f;
    int connector=rest_line && part->peak<=.35f;
    /* Start below the wall connector cruise. Only aligned, same-sign
     * queued samples qualify. Freeze on braking or a large transient. */
    float minimum=rest_line ? .012f : .25f;
    if (!dt || dt>MAX_SAMPLE_MS || (part->kind!=SEG_LINE && part->kind!=SEG_REVERSE) ||
        fabsf(vx)<minimum || fabsf(r->velocity.yaw)>(rest_line ? .24f : .15f) ||
        fabsf(route.tracking.heading)>.08f || route.tracking.braking) return;
    /* Sample midpoint plus the 30 ms observer. Differential wheel torque
     * may arrive before the common drive. Only learn the residual that
     * cannot be explained by either delay, in pre-wire ROS units. */
    float age=.001f*(r->ops_age_ms+.5f*dt+30.f);
    float delayed,slow;
    if (!delayed_yaw((rest_line ? fmaxf(.115f,route.yaw_lag_s) : route.yaw_lag_s)+age,vx,&delayed) ||
        !delayed_yaw(route.lag_s+age,vx,&slow)) return;
    float expected=r->velocity.yaw+route.yaw_fit*vx;
    delayed=fmaxf(fminf(slow,delayed),fminf(expected,fmaxf(slow,delayed)));
    float estimate=clamp((delayed-r->velocity.yaw)/vx,.18f);
    float tau=fabsf(route.yaw_fit)<.05f ? 55.f : 115.f;
    if (connector) tau=45.f;
    if (!rest_line) tau=fabsf(route.yaw_fit)<.05f ? 85.f : 165.f;
    float alpha=(float)dt/(tau+(float)dt);
    route.yaw_fit+=alpha*(estimate-route.yaw_fit);
    /* Hysteresis: avoid learning alternating ripple on a balanced chassis. */
    float threshold=route.yaw_bias_per_m==0.f ? .044f : .016f;
    route.yaw_bias_per_m=fabsf(route.yaw_fit)>threshold ? clamp(route.yaw_fit,.18f) : 0.f;
}

/* Local prediction excludes ROS smoothing and serial round trips. Use measured
 * velocity and the preceding body request over the outstanding motor update. */
static segment_vec_t forecast(const route_report_t *r)
{
    segment_vec_t p=r->pose, v=r->velocity, u=r->command;
    const ops_segment_t *part=&route.part[r->index];
    uint8_t turn=part->kind==SEG_TURN;
    float request=turn ? fabsf(u.yaw) : fabsf(u.x);
    segment_vec_t prior=route.history[route.head];
    float rise=request-(turn ? fabsf(prior.yaw) : fabsf(prior.x));
    float measured=turn ? fabsf(v.yaw) : fabsf(v.x);
    float age=.001f*r->ops_age_ms;
    if ((turn || part->kind==SEG_LINE || part->kind==SEG_REVERSE) && part->initial==0.f &&
        rise>.009f*part->accel && measured>.16f*part->peak && request<.98f*part->peak && request>measured &&
        route.tracking.progress<.45f*(turn ? fabsf(part->sweep) :
            hypotf(part->b.x-part->a.x,part->b.y-part->a.y))) {
        float ramp=turn ? ops_turn_accel(&route.tracking,part) : part->accel;
        float raw=(request-measured)/ramp-.022f-age;
        if (turn) {
            route.yaw_lag_s+=.26f*(fmaxf(.035f,fminf(.152f,raw))-route.yaw_lag_s);
        } else {
            /* Match the measured speed against the actual launch ramp, which
             * can have a smaller slope on reverse or after a turn. Subtract
             * age and the ~40 ms midpoint + observer delay exactly once. */
            float hi=request;
            for (unsigned j=0; j<19U; ++j) {
                float lo=fabsf(route.history[(route.head+j)%HISTORY].x);
                if (hi-lo<.0005f) break;
                if (lo<=measured) {
                    raw=.020f*(1.f+j+(hi-measured)/(hi-lo))-.040f-age;
                    route.lag_s+=.32f*(fmaxf(.055f,fminf(.260f,raw))-route.lag_s);
                    break;
                }
                hi=lo;
            }
        }
    }
    route.head=(route.head+HISTORY-1U)%HISTORY;
    route.history[route.head]=u;
    identify_side(r,part);
    /* Integrate pending commands instead of extrapolating the last (possibly
     * already reversed) sample across the entire serial / drive delay. */
    float lag=route.lag_s+age, yaw_lag=route.yaw_lag_s+age;
    if ((part->kind==SEG_LINE || part->kind==SEG_REVERSE) && part->initial==0.f && part->final==0.f)
        yaw_lag=fminf(.18f,fmaxf(.115f,route.yaw_lag_s)) + age;
    float x=0.f,y=0.f,angle=0.f;
    float lateral_lag=route.side.lag+age;
    for (unsigned i=0U; i<HISTORY && (lag>0.f || lateral_lag>0.f || yaw_lag>0.f); ++i) {
        segment_vec_t h=route.history[(route.head+i)%HISTORY];
        float dt=fminf(.020f,lag);
        lag-=dt;
        x+=dt*h.x;
        float side_dt=fminf(.020f,lateral_lag);
        lateral_lag-=side_dt;
        y+=side_dt*h.y*route.side.gain;
        float yaw_dt=fminf(.020f,yaw_lag);
        yaw_lag-=yaw_dt;
        /* The compensation cancels mechanical yaw, not a commanded turn. */
        angle+=yaw_dt*(h.yaw-route.yaw_bias_per_m*h.x);
    }
    float c=cosf(p.yaw+.5f*angle), s=sinf(p.yaw+.5f*angle);
    p.x+=c*x-s*y; p.y+=s*x+c*y; p.yaw=wrap(p.yaw+angle);
    return p;
}

/* Only on the outgoing tangent. Keep steering while holding back forward
 * motion. Duplicate OPS frames cannot qualify as sustained convergence. */
static uint8_t rejoin_lane(const segment_input_t *in,segment_vec_t *u)
{
    lane_t *lane=&route.lane;
    if (lane->released) return NAV_OK;
    uint32_t ms=in->sample_ms;
    float e=fabsf(route.tracking.cross), h=route.tracking.heading;
    float drift=cosf(h)*in->velocity.y-sinf(h)*in->velocity.x;
    float ahead=route.tracking.cross+cosf(in->actual.yaw+h)*(in->predicted.y-in->actual.y)
               -sinf(in->actual.yaw+h)*(in->predicted.x-in->actual.x);
    if (!lane->n) lane->start=lane->improved=ms;
    uint32_t dt=ms-lane->history[(lane->head+17U)%18U].ms;
    if (dt>60U) { lane->aligned=0; lane->n=0; }
    if (!lane->n || dt) {
        lane->history[lane->head].ms=ms;
        lane->history[lane->head].error=e;
        lane->head=(lane->head+1U)%18U;
        if (lane->n<18U) lane->n++;
    }
    float early=0.f, late=0.f;
    unsigned ne=0,nl=0;
    uint32_t oldest=0;
    for (unsigned j=0; j<lane->n; ++j) {
        unsigned i=(lane->head+17U-j)%18U;
        uint32_t age=ms-lane->history[i].ms;
        if (age<=100U) { late+=lane->history[i].error; nl++; }
        if (age>=200U) { early+=lane->history[i].error; ne++; }
        oldest=age;
        if (age>=300U) break;
    }
    int better=oldest>=300U && ne && nl && early/ne-late/nl>=.0005f;
    if (better || e<.005f) lane->improved=ms;
    /* Release a converging tangent immediately. A worsening exit still has
     * a bounded distance and a 500 ms no-progress timeout. */
    int clear=e<=.010f && (better || fabsf(ahead)<e ||
        (e<=.005f && fabsf(ahead)<.006f && fabsf(h)<.045f));
    if (e<.005f && fabsf(ahead)<.005f && fabsf(drift)<.015f &&
        fabsf(h)<RAD_PER_DEG && fabsf(in->velocity.yaw)<.08f) {
        if (!lane->aligned) lane->since=ms;
        lane->aligned=1;
        if (ms-lane->since>=100U) { lane->released=1; return NAV_OK; }
    } else lane->aligned=0;
    float s=route.tracking.progress;
    if (clear) {
        if (s>=.120f || (e>.005f && better)) lane->released=1;
        return NAV_OK;
    }
    if (s>=.220f || ms-lane->start>=2500U) return NAV_RECOVERY_LIMIT;
    if (ms-lane->improved>=500U) return NAV_NO_CONVERGENCE;
    float cap=s<.120f ? fmaxf(.09f,in->previous.x-1.60f*.020f) :
              !better ? 0.f : fminf(.09f,2.5f*(.220f-s));
    u->x=clamp(u->x,cap);
    return NAV_OK;
}

void segment_route_tick(const ops_pose_t *ops,uint32_t now,uint8_t allowed,
                        uint8_t stopped,route_output_t *out)
{
    *out=(route_output_t){0};
    if (!segment_route_busy()) return;
    route_report_t *r=&route.status;
    r->tick=now;
    uint32_t age=now-ops->last_pose_ms;
    r->ops_age_ms=(uint16_t)(age>65535U ? 65535U : age);
    if (!allowed) { segment_route_cancel(NAV_INHIBITED); return; }
    uint32_t prior_sample=route.sample;
    uint8_t error=observe(ops,now);
    if (error) { segment_route_cancel(error); return; }
    if (r->state!=NAV_RUNNING) {
        if (now-route.last_packet>UPLOAD_MS) segment_route_cancel(NAV_TIMED_OUT);
        return;
    }
    if (now-route.last_packet>RK_LINK_TIMEOUT_MS || now-route.started>route.timeout) {
        segment_route_cancel(NAV_TIMED_OUT);
        return;
    }
    if (route.finishing) {
        if (stopped && hypotf(r->velocity.x,r->velocity.y)<=.009f &&
            fabsf(r->velocity.yaw)<=.045f) {
            segment_vec_t goal=route.part[r->index].b;
            if (hypotf(r->pose.x-goal.x,r->pose.y-goal.y)>.004f ||
                fabsf(wrap(r->pose.yaw-goal.yaw))>.00872665f)
                route.finishing=0;
            else r->state=NAV_DONE;
        }
        return;
    }
    segment_input_t in={r->pose,forecast(r),r->velocity,r->command,route.sample,now,1};
    segment_vec_t u={0};
    const ops_segment_t *part;
    segment_result_t result;
    /* The for-loop consumes at most the uploaded part count. Never issue the
     * zero-initialized arrival command on a rolling junction. */
    for (;;) {
        part=&route.part[r->index];
        const uint8_t is_final_part=(r->index+1U==r->count);
        route.tracking.intermediate=!is_final_part;
        /* Retain the low-speed single-line commissioning command. The
         * calibrated acceleration schedule only applies to multipart maps. */
        route.tracking.map_profile=r->count>1U;
        route.tracking.profile=r->count>1U || part->peak>.30f ||
            (part->kind!=SEG_LINE && part->kind!=SEG_REVERSE);
        /* Do not amplify the previous street's fit on a short wall
         * connector. Re-identify from same-direction samples only. */
        if (!route.tracking.seen && (part->kind==SEG_LINE || part->kind==SEG_REVERSE)
                && part->peak<=.35f && route.tracking.map_profile)
            route.yaw_fit=route.yaw_bias_per_m=0.f;
        route.tracking.yaw_bias_per_m=route.yaw_bias_per_m;
        route.tracking.lag_s=route.lag_s;
        route.tracking.pivot_entry=r->index && part->kind==SEG_TURN;
        route.tracking.after_turn=r->index && route.part[r->index-1].kind==SEG_TURN;
        route.tracking.side_gain=route.side.gain;
        route.tracking.side_lag=route.side.lag;
        route.tracking.rolling=r->index && ops_segment_locked(part-1);
        route.tracking.next=is_final_part ? NULL : part+1;
        if (!is_final_part) route.tracking.next_kind=part[1].kind;
        result=ops_segment_track(&route.tracking,part,&in,&u,&r->diag);
        if (result!=SEG_ARRIVED || is_final_part) break;
        ++r->index;
        if (route.part[r->index].kind==SEG_SLIDE) {
            /* A pivot may separate two opposite slides. Keep the learned
             * gain/lag but discard regression sums from the previous axis. */
            route.side.vv=0.f;
            memset(route.side.fit,0,sizeof(route.side.fit));
        }
        float carry=part->final>0.f ? route.tracking.normal : 0.f;
        route.tracking=(segment_state_t){0};
        route.tracking.speed=part->final;
        route.tracking.normal=carry;
        route.lane=(lane_t){0};
        /* Keep in.previous and the pending wheel forecast from the last
         * physical tick, even when progress changes segment this tick. */
    }
    r->progress=route.tracking.progress;
    r->cross=route.tracking.cross;
    r->heading=route.tracking.heading;
    if (result>=SEG_INVALID) {
        segment_route_cancel(result==SEG_LOST ? NAV_TRACK_LOST : NAV_BAD_PACKET);
        return;
    }
    if (result==SEG_TRACKING) identify_yaw(part,route.sample-prior_sample);
    if (result==SEG_TRACKING && r->index && part->kind==SEG_LINE &&
        route.part[r->index-1U].kind==SEG_ARC && !ops_segment_locked(&route.part[r->index-1U])) {
        float before=u.x;
        error=rejoin_lane(&in,&u);
        if (before!=u.x) r->diag.limits|=SEG_LIMIT_LANE;
        if (error) { segment_route_cancel(error); return; }
    }
    if (ops_segment_locked(part) && result==SEG_TRACKING) {
        float disturbance=route.side.slip;
        disturbance-=clamp(disturbance,.005f);
        float correction=disturbance*u.y<0.f ? .40f+.45f*fminf(1.f,fabsf(u.y)*route.side.gain/.20f) : .85f;
        u.y-=correction*disturbance/route.side.gain;
    }
    const map_config_t *m=&route.frame;
    if (fabsf(u.x)>m->max_x || fabsf(u.y)>m->max_y || fabsf(u.yaw)>m->max_w)
        r->diag.limits|=SEG_LIMIT_AXIS;
    u.x=clamp(u.x,m->max_x);
    u.y=clamp(u.y,m->max_y);
    u.yaw=clamp(u.yaw,m->max_w);
    /* Preserve yaw and lateral authority when a wheel saturates. */
    const float wheel_cap=CHASSIS_WHEEL_LIMIT_RPM*CHASSIS_WHEEL_RADIUS_MM*6.28318531f/60000.f;
    const float arm=.001f*(CHASSIS_HALF_LENGTH_MM+CHASSIS_HALF_WIDTH_MM);
    float yaw_room=wheel_cap-arm*fabsf(u.yaw*m->rotation);
    if (fabsf(u.y*m->lateral)>yaw_room) {
        u.y=clamp(u.y,fmaxf(0.f,yaw_room)/fabsf(m->lateral));
        r->diag.limits|=SEG_LIMIT_WHEELS;
    }
    float remaining=yaw_room-fabsf(u.y*m->lateral);
    if (fabsf(u.x)>remaining) r->diag.limits|=SEG_LIMIT_WHEELS;
    u.x=clamp(u.x,fmaxf(0.f,remaining));
    r->command=u;
    out->forward_mm_s=1000.f*u.x;
    out->left_mm_s=1000.f*m->lateral*u.y;
    out->yaw_deg_s=m->rotation*u.yaw/RAD_PER_DEG;
    /* S starts below the old 0.10 rad/s threshold. Balance the initial
     * pulses too. The existing denominator floor limits the correction. */
    if (part->kind==SEG_TURN && u.x==0.f && u.y==0.f &&
        (fabsf(u.yaw)>.10f || (route.tracking.profile && !route.tracking.braking && u.yaw!=0.f))) {
        /* The centre stays fixed. Project predicted centre error onto
         * the current wheel diagonals. Opposite wheel gains change by
         * equal and opposite amounts so the nominal yaw scale is unchanged.
         * A floor on the denominator fades the trim during braking. */
        float dx=part->a.x-in.predicted.x, dy=part->a.y-in.predicted.y;
        float c=cosf(in.predicted.yaw), s=sinf(in.predicted.yaw);
        float x=(dx*c+dy*s)*CHASSIS_GAIN_FORWARD;
        float y=(dy*c-dx*s)*m->lateral*CHASSIS_GAIN_LEFT;
        float spin=arm*m->rotation*u.yaw*CHASSIS_GAIN_YAW;
        float gain=(r->index+1U==r->count ? 6.f : 4.5f)/copysignf(fmaxf(fabsf(spin),.210f),spin);
        out->balance_fl=clamp(gain*(y-x),.075f);
        out->balance_fr=clamp(gain*(y+x),.075f);
    }
    if (result==SEG_ARRIVED) route.finishing=1;
    out->intermediate=r->index+1U<r->count;
    out->slide=part->kind==SEG_SLIDE;
}
