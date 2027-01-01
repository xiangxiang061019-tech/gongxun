#include "nav/traj_spline.h"
#include <string.h>

#if defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__
#error "Motion input validation requires NaN/Inf-aware arithmetic"
#endif

/* Symmetric jerk ramps around constant acceleration. Tiny moves use
 * triangular acceleration, no fixed minimum speed or distance. */
static float transition(float dv,float a,float *ramp,float *hold)
{
    *ramp=fminf(.085f,sqrtf(fmaxf(0,dv)*.085f/a));
    *hold=fmaxf(0,dv/a-*ramp);
    return 2*(*ramp)+*hold;
}

static float travel(s_curve_t *p,float v,float a)
{
    float up=transition(v-p->v0,a,&p->dt[0],&p->dt[1]);
    float dn=transition(v-p->vf,a,&p->dt[4],&p->dt[5]);
    p->dt[2]=p->dt[0];
    p->dt[6]=p->dt[4];
    return .5f*((p->v0+v)*up+(p->vf+v)*dn);
}

uint8_t scurve_plan(s_curve_t *p,float length,float v0,float vmax,float vf,float a)
{
    float lo=fmaxf(v0,vf),hi=vmax;
    if(!(v0>=0 && vf>=0 && vmax>0 && vmax>=lo && a>0 && length>0)) return 0;
    *p=(s_curve_t){.length=length,.v0=v0,.vf=vf};
    if(travel(p,lo,a)>length+1.e-6f) return 0;
    if(travel(p,hi,a)>length) {
        for(unsigned i=0;i<20;i++) {
            float mid=.5f*(lo+hi);
            if(travel(p,mid,a)<=length) lo=mid;
            else hi=mid;
        }
        hi=lo;
    }
    if(hi<=0) return 0;
    float remaining=length-travel(p,hi,a);
    p->dt[3]=fmaxf(0,remaining)/hi;
    p->jerk[0]=p->jerk[6]=a/.085f;
    p->jerk[2]=p->jerk[4]=-a/.085f;
    for(unsigned i=0;i<7;i++) p->total+=p->dt[i];
    return isfinite(p->total) && p->total>0.f;
}

float scurve_eval(const s_curve_t *p,float t,float *v)
{
    float x=0,a=0,speed=p->v0;
    if(t>=p->total) { *v=p->vf; return p->length; }
    for(unsigned i=0;i<7 && t>0;i++) {
        float dt=fminf(t,p->dt[i]),j=p->jerk[i];
        x+=dt*(speed+dt*(.5f*a+dt*j/6.f));
        speed+=dt*(a+.5f*j*dt);
        a+=j*dt;
        t-=dt;
    }
    *v=speed;
    return clip(x,0,p->length);
}

void hermite(const traj_seg_t *s,float u,vec3 *q,vec3 *d,vec3 *dd)
{
    vec3 a={s->ax,s->ay,s->a_yaw},delta={s->bx-s->ax,s->by-s->ay,s->sweep};
    vec3 ta={s->tax,s->tay,s->ta_yaw},tb={s->tbx,s->tby,s->tb_yaw};
    vec3 b=diff(diff(mul(delta,3),mul(ta,2)),tb),c=diff(add(ta,tb),mul(delta,2));
    *q=add(a,mul(add(ta,mul(add(b,mul(c,u)),u)),u));
    *d=add(ta,mul(add(mul(b,2),mul(c,3*u)),u));
    *dd=add(mul(b,2),mul(c,6*u));
}

static float speed_at(const traj_seg_t *s,float u)
{
    vec3 q,d,a;
    hermite(s,u,&q,&d,&a);
    return norm(d.x,d.y);
}

static float arc_between(const traj_seg_t *s,float lo,float hi)
{
    float mid=(lo+hi)*.5f,off=(hi-lo)*.288675135f;
    return .5f*(hi-lo)*(speed_at(s,mid-off)+speed_at(s,mid+off));
}

static float parameter(const trajectory_t *t,float x)
{
    const traj_seg_t *s=t->seg+t->index;
    const segment_plan_t *p=&t->plan[t->index];
    if((s->flags&PURE_TURN) || p->linear) return x/t->law.length;
    if(x>=t->law.length) return 1;
    unsigned i=0;
    while(i<ARC_CELLS-1 && x>p->arc[i+1]) ++i;
    float lo=(float)i/ARC_CELLS;
    float u=lo+(x-p->arc[i])/(ARC_CELLS*(p->arc[i+1]-p->arc[i]));
    return clip(u-(arc_between(s,lo,u)+p->arc[i]-x)/fmaxf(1.e-7f,speed_at(s,u)),lo,lo+1.f/ARC_CELLS);
}

/* Work in the XY arc domain. For each cell bound the derivatives on
 * the WHOLE interval. A sample-only speed cap misses yaw extrema when
 * a short end tangent is paired with a large second derivative.
 *
 * h = psi'/g, h_s = (psi'' - h t.dd)/g^2. The body tangent rotates at
 * kappa-h per metre. Thus D = body tangent +/- L*h (with the slide
 * ratio on y) gives the wheel speed D*v and acceleration D*a+D_s*v^2.
 * A uniform time stretch scales these by 1/r and 1/r^2 respectively.
 * This is upload-time work, never part of the 100 Hz control task. */
static float envelope_cell(const traj_seg_t *s,const s_curve_t *law,vec3 third,
                           float mid,float radius,float left,float right,float max_w)
{
    vec3 q,d,dd;
    hermite(s,mid,&q,&d,&dd);
    float g=norm(d.x,d.y),ddxy=norm(dd.x,dd.y),jxy=norm(third.x,third.y);
    float dg=radius*(ddxy+.5f*radius*jxy);
    float lo=g-dg,hi=g+dg;
    if(lo<1.e-5f) return INFINITY;
    float inv=1.f/lo,inv2=inv*inv;
    float dw=fabsf(dd.w)+radius*fabsf(third.w);
    float dwmax=fabsf(d.w)+radius*dw;
    float h=dwmax*inv;
    float hs=(dw+h*(ddxy+radius*jxy))*inv2;
    float cross=d.x*dd.y-d.y*dd.x;
    /* (cross(d,dd))' = cross(d,third). */
    float cross_delta=radius*(fabsf(d.x*third.y-d.y*third.x)+dg*jxy);
    float kt=(fabsf(cross-d.w*g*g)+cross_delta+
              radius*dw*hi*hi+fabsf(d.w)*dg*(hi+g))*inv2*inv;
    float rot_bound=radius*hi*kt;
    vec3 b=rotate(mul(d,1.f/g),-q.w);
    float scale=sqrtf(1.f+sq(CHASSIS_SLIDE_RATIO));
    float front=fminf(scale,fabsf(b.x)+CHASSIS_SLIDE_RATIO*fabsf(b.y)+scale*rot_bound);
    float side=fminf(scale,fabsf(b.y)+CHASSIS_SLIDE_RATIO*fabsf(b.x)+scale*rot_bound);
    float bound=front+ARM_M*h,rate=side*kt+ARM_M*hs;
    float j=law->jerk[0],a=j*fmaxf(law->dt[0],law->dt[4]);
    float top=law->v0+j*law->dt[0]*(law->dt[0]+law->dt[1]);
    float v2=fminf(sq(top),fminf(sq(law->v0)+2*a*right,
                                sq(law->vf)+2*a*fmaxf(0,law->length-left)));
    /* At a moving knot the S-curve acceleration starts and ends at 0.
     * Bound elapsed time via the minimum speed during that ramp. */
    float up=j*law->dt[0],dn=j*law->dt[4];
    float up_len=.5f*(top+law->v0)*(2*law->dt[0]+law->dt[1]);
    float dn_len=.5f*(top+law->vf)*(2*law->dt[4]+law->dt[5]);
    if(left>up_len) up=0;
    else if(law->v0>0) up=fminf(up,j*right/law->v0);
    if(right<law->length-dn_len) dn=0;
    else if(law->vf>0) dn=fminf(dn,j*fmaxf(0,law->length-left)/law->vf);
    a=fmaxf(up,dn);
    /* Leave ten percent of wheel slew to the feedback/CBF layer at
     * the lower traction boundary, even during simultaneous yaw. */
    float stretch2=fmaxf((bound*a+rate*v2)/(.90f*WHEEL_ACC),(h*a+hs*v2)/7.4f);
    return fmaxf(stretch2,v2*fmaxf(sq(h/max_w),sq(bound/(.87f*WHEEL_MAX))));
}

static float stretch(const traj_seg_t *s,const segment_plan_t *p,const s_curve_t *law,float max_w)
{
    vec3 q,d,dd,first;
    hermite(s,0,&q,&d,&first);
    hermite(s,1,&q,&d,&dd);
    vec3 third=diff(dd,first);
    float worst=1.f;
    for(unsigned i=0;i<ARC_CELLS;i++) {
        float a=(float)i/ARC_CELLS,b=(float)(i+1)/ARC_CELLS;
        /* Bound g below, psi' above, and refine only cells which can
         * actually limit this plan. No recursion on the RTOS stack. */
        for(unsigned n=1;n<=16;n*=2) {
            float radius=.5f*(b-a)/n,limit=0;
            float left=p->arc[i];
            for(unsigned k=0;k<n;k++) {
                float u=a+(2*k+1)*radius;
                float right=k+1==n ? p->arc[i+1]:p->arc[i]+arc_between(s,a,u+radius);
                float factor=envelope_cell(s,law,third,u,radius,left-1.e-6f,right+1.e-6f,max_w);
                limit=fmaxf(limit,factor);
                if(!isfinite(limit)) break;
                left=right;
            }
            if(limit<=worst || n==16) { worst=fmaxf(worst,limit); break; }
        }
    }
    return sqrtf(worst);
}

/* Scale a complete rolling chain together. The uploaded SEG bytes,
 * endpoint derivatives and CRC remain untouched. */
static void coordinate_plans(trajectory_t *t)
{
    for(unsigned i=0;i<t->loaded;) {
        unsigned end=i;
        float factor=1;
        do {
            factor=fmaxf(factor,t->plan[end].stretch);
            ++end;
        } while(end<t->loaded && t->seg[end-1].v_final>0);
        while(i<end) t->plan[i++].stretch=factor;
    }
}

static uint8_t prepare(trajectory_t *t)
{
    const traj_seg_t *s=t->seg+t->index;
    segment_plan_t *p=&t->plan[t->index];
    float length=0,v=s->v_peak,a=s->a_max;
    p->linear=fabsf(s->tax-(s->bx-s->ax))+fabsf(s->tay-(s->by-s->ay))+
              fabsf(s->tbx-s->tax)+fabsf(s->tby-s->tay)<1.e-6f;
    if(s->flags&PURE_TURN) {
        length=fabsf(s->sweep);
        v=fminf(v,fminf(traj_frame(t)->max_w,.87f*WHEEL_MAX/ARM_M));
        a=fminf(a,3.8f);
    } else {
        float bound=0,ratio=0,curvature=0;
        p->arc[0]=0;
        for(unsigned i=0;i<=ARC_CELLS;i++) {
            float u=(float)i/ARC_CELLS;
            vec3 q,d,dd;
            hermite(s,u,&q,&d,&dd);
            float g=norm(d.x,d.y);
            if(g<.00001f) return 0;
            if(i) {
                length+=arc_between(s,u-1.f/ARC_CELLS,u);
                p->arc[i]=length;
            }
            vec3 b=rotate(mul(d,1/g),-q.w);
            ratio=fmaxf(ratio,fabsf(d.w)/g);
            bound=fmaxf(bound,fabsf(b.x)+CHASSIS_SLIDE_RATIO*fabsf(b.y)+ARM_M*fabsf(d.w)/g);
            curvature=fmaxf(curvature,fabsf(d.x*dd.y-d.y*dd.x)/(g*g*g));
        }
        if(fabsf(length-s->length)>fmaxf(.003f,.035f*length)) return 0;
        v=fminf(v,fminf(traj_frame(t)->max_v,.87f*WHEEL_MAX/bound));
        v=fminf(v,traj_frame(t)->max_w/fmaxf(ratio,.001f));
        v=fminf(v,sqrtf(.65f/fmaxf(.01f,curvature)));
        a=fminf(a,1.50f/bound);
    }
    s_curve_t law;
    if(!scurve_plan(&law,length,s->v_init,v,s->v_final,a)) return 0;
    p->dt[0]=law.dt[0]; p->dt[1]=law.dt[1]; p->dt[2]=law.dt[3];
    p->dt[3]=law.dt[4]; p->dt[4]=law.dt[5];
    p->jerk=law.jerk[0]; p->length=law.length; p->total=law.total;
    p->stretch=(s->flags&PURE_TURN)?1.f:stretch(s,p,&law,traj_frame(t)->max_w);
    return isfinite(p->stretch) && isfinite(law.total*p->stretch);
}

static void select_plan(trajectory_t *t)
{
    const segment_plan_t *p=&t->plan[t->index];
    const traj_seg_t *s=&t->seg[t->index];
    float r=p->stretch,j=p->jerk/(r*r*r);
    t->law=(s_curve_t){{p->dt[0]*r,p->dt[1]*r,p->dt[0]*r,p->dt[2]*r,p->dt[3]*r,p->dt[4]*r,p->dt[3]*r},
        {j,0,-j,0,-j,0,j},p->total*r,p->length,s->v_init/r,s->v_final/r};
}

/* At nonzero junction speed test derivatives w.r.t. arc length, including
 * the yaw second derivative. At rest both time derivatives vanish. */
static uint8_t join_ok(const traj_seg_t *a,const traj_seg_t *b)
{
    if(norm(a->bx-b->ax,a->by-b->ay)>.0001f || fabsf(wrap(a->b_yaw-b->a_yaw))>.0001f ||
       fabsf(a->v_final-b->v_init)>.00001f) return 0;
    if(!a->v_final || !b->v_init) return !a->v_final && !b->v_init;
    if(!(a->flags&ROLLING_EXIT) || ((a->flags|b->flags)&PURE_TURN)) return 0;
    vec3 q,d,e,f,g;
    hermite(a,1,&q,&d,&e); hermite(b,0,&q,&f,&g);
    float l=norm(d.x,d.y),m=norm(f.x,f.y);
    if(l<1.e-5f || m<1.e-5f) return 0;
    /* g is the translational metric. Never include yaw in t.dd_xy. */
    vec3 t={d.x/l,d.y/l,0},u={f.x/m,f.y/m,0};
    float ta=dot(t,e),tb=dot(u,g),ha=d.w/l,hb=f.w/m;
    float dha=(e.w-ha*ta)/(l*l),dhb=(g.w-hb*tb)/(m*m);
    vec3 ka={(e.x-t.x*ta)/(l*l),(e.y-t.y*ta)/(l*l),0};
    vec3 kb={(g.x-u.x*tb)/(m*m),(g.y-u.y*tb)/(m*m),0};
    return dot(diff(t,u),diff(t,u))<1.e-8f && dot(diff(ka,kb),diff(ka,kb))<1.e-6f &&
           fabsf(ha-hb)<1.e-4f && fabsf(dha-dhb)<1.e-3f;
}

static uint8_t finite_fields(const uint8_t *p,unsigned n)
{
    for(unsigned i=0;i<n;i++) {
        /* IEEE-754 binary32 magnitude, rejecting NaNs (including sNaN)
         * and infinities before any floating-point instruction. */
        uint32_t bits;
        memcpy(&bits,p+4*i,4);
        if((bits&0x7fffffffU)>0x42c80000U) return 0; /* |value| > 100 */
    }
    return 1;
}

uint8_t traj_upload(trajectory_t *t,const uint8_t *p,uint16_t n,unsigned port)
{
    if(!n) return BAD_PARAM;
    if(t->state==T_RUNNING) return BUSY;
    if(p[0]==0 && n==sizeof(traj_begin_t)) {
        traj_begin_t h;
        memcpy(&h,p,n);
        if((h.flags&~TRAJ_FLAG_FAST_DOCK) || !h.count || h.count>24 || !h.token || h.timeout_ms<100 || h.timeout_ms>600000 ||
           !finite_fields(p+12,11) || h.max_v<=0 || h.max_v>1.5f || h.max_w<=0 || h.max_w>6 ||
           fabsf(h.x_sign)!=1 || fabsf(h.y_sign)!=1 || fabsf(h.yaw_sign)!=1) return BAD_PARAM;
        t->head=h;
        t->nudge.token=0;
        t->owner=(uint8_t)port;
        t->loaded=t->index=t->err=0;
        t->completed=t->ref.s=0;
        t->crc=r1_crc(0xffff,p,n);
        t->state=T_LOADING;
        return ACK_OK;
    }
    if(t->state!=T_LOADING || t->owner!=port) return BAD_STATE;
    if(p[0]==1 && n==sizeof(traj_seg_t)) {
        traj_seg_t s;
        memcpy(&s,p,n);
        if(s.idx!=t->loaded || s.idx>=t->head.count || s.res || s.token!=t->head.token ||
           (s.flags&~31U) || !finite_fields(p+8,18) ||
           fabsf(s.ta_yaw)>4*PI_F || fabsf(s.tb_yaw)>4*PI_F ||
           ((s.flags&PURE_TURN) && (s.ta_yaw!=0 || s.tb_yaw!=0 || s.v_init!=0 || s.v_final!=0)) ||
           fabsf(wrap(s.b_yaw-s.a_yaw-s.sweep))>.001f || fabsf(s.sweep)>2*PI_F+.001f ||
           s.a_max<=0 || s.a_max>10 || s.v_peak<=0 || s.v_init<0 || s.v_final<0 ||
           (!s.idx && s.v_init) || (s.idx+1==t->head.count && s.v_final) ||
           ((s.flags&CBF_EN) && (s.left<=s.margin || s.right<=s.margin || !s.gamma || s.gamma>3000)) ||
           ((s.flags&PURE_TURN) ? (norm(s.bx-s.ax,s.by-s.ay)>.0001f ||
              fabsf(s.sweep)<.0001f || norm(s.tax,s.tay)+norm(s.tbx,s.tby)>.0001f) : s.length<=0) ||
           (s.idx && !join_ok(&t->seg[s.idx-1],&s))) return BAD_PARAM;
        t->seg[s.idx]=s;
        t->index=s.idx;
        if(!prepare(t)) return BAD_PARAM;
        t->crc=r1_crc(t->crc,p,n);
        ++t->loaded;
        return ACK_OK;
    }
    if(p[0]==2 && n==sizeof(traj_commit_t)) {
        traj_commit_t c;
        memcpy(&c,p,n);
        if(c.token!=t->head.token || c.res || t->loaded!=t->head.count) return BAD_PARAM;
        if(c.crc!=t->crc) return CRC_FAIL;
        coordinate_plans(t);
        t->state=T_READY;
        t->index=0;
        return ACK_OK;
    }
    return BAD_PARAM;
}
vec3 traj_map(const traj_begin_t *h,vec3 ops)
{
    vec3 q=rotate((vec3){h->ox+h->x_sign*ops.x,h->oy+h->y_sign*ops.y,0},h->angle);
    q.x+=h->tx; q.y+=h->ty;
    q.w=wrap(h->angle+h->yaw_offset+h->yaw_sign*ops.w);
    return q;
}

void traj_halt(trajectory_t *t,uint8_t err)
{
    t->state=err ? T_FAULT:T_ABORTED;
    t->err=err;
}

uint8_t traj_action(trajectory_t *t,const traj_ctrl_t *c,vec3 ops,uint32_t now,unsigned port)
{
    if(c->res || c->mode>2 || !c->token || c->action<1 || c->action>4) return BAD_PARAM;
    if(c->action!=4 && (c->token!=traj_frame(t)->token || port!=t->owner)) return BAD_STATE;
    if(c->action==3) { traj_halt(t,0); return ACK_OK; }
    if(c->action==2) {
        if(t->state!=T_RUNNING) return BAD_STATE;
        t->pulse_ms=now;
        return ACK_OK;
    }
    if(t->state==T_RUNNING) return BUSY;
    if(c->action==4) {
        if(!c->timeout_ms || c->vmax>1000 || c->wmax>36000) return BAD_PARAM;
        traj_begin_t frame=t->head;
        if(!frame.token || c->mode!=2)
            frame=(traj_begin_t){.x_sign=1,.y_sign=1,.yaw_sign=1};
        vec3 q=traj_map(&frame,ops);
        vec3 delta={c->dx*.0001f,c->dy*.0001f,c->dyaw*.01f*RAD};
        if(c->mode==0) delta=rotate(delta,q.w);
        float len=norm(delta.x,delta.y);
        if((!len && !delta.w) || (c->mode==1 && len) || (len && !c->vmax) ||
           (delta.w && !c->wmax) || fabsf(delta.w)>PI_F+.0001f) return BAD_PARAM;
        frame.flags=0; /* A map NUDGE must not inherit FAST_DOCK. */
        frame.token=c->token; frame.count=1; frame.timeout_ms=c->timeout_ms;
        frame.max_v=c->vmax?c->vmax*.001f:.05f;
        frame.max_w=c->wmax?c->wmax*(.01f*RAD):.30f;
        t->nudge=frame;
        t->owner=(uint8_t)port;
        t->seg[0]=(traj_seg_t){.flags=len?0:PURE_TURN,.token=c->token,
            .ax=q.x,.ay=q.y,.a_yaw=q.w,.tax=delta.x,.tay=delta.y,
            .bx=q.x+delta.x,.by=q.y+delta.y,.b_yaw=wrap(q.w+delta.w),
            .tbx=delta.x,.tby=delta.y,.sweep=delta.w,.length=len,
            .v_peak=len?frame.max_v:frame.max_w,.a_max=len?1.2f:3.f};
    } else if(t->state!=T_READY) return BAD_STATE;
    vec3 q=traj_map(traj_frame(t),ops);
    if(norm(q.x-t->seg[0].ax,q.y-t->seg[0].ay)>.080f ||
       fabsf(wrap(q.w-t->seg[0].a_yaw))>.25f) return BAD_STATE;
    t->index=t->stale=t->quiet=t->settle=t->err=t->limits=0;
    t->checked_stamp=now-100U;
    t->elapsed=t->completed=t->ref.s=0;
    t->start_ms=t->pulse_ms=now;
    if(c->action==4 && !prepare(t)) { traj_halt(t,TE_PATH); return BAD_PARAM; }
    select_plan(t);
    t->state=T_RUNNING;
    return ACK_OK;
}

/* A one-millimetre oscillation can give alternating EKF velocities at
 * rest. Require consecutive corroborated measurements before accepting
 * their low-pass error. Never smooth a barrier or the feedback to LQR. */
static uint8_t dwell(trajectory_t *t,const traj_seg_t *s,vec3 q,vec3 v)
{
    if(t->stale) return 0;
    vec3 e={q.x-s->bx,q.y-s->by,0};
    float distance=norm(e.x,e.y),speed=norm(v.x,v.y);
    uint8_t fast=(traj_frame(t)->flags&TRAJ_FLAG_FAST_DOCK)!=0;
    float band=fast?.0035f:.00125f,max_speed=fast?.022f:.009f;
    uint8_t yaw_ok=fabsf(wrap(s->b_yaw-q.w))<=(fast?.0061f:.095f*RAD) &&
                   fabsf(v.w)<(fast?.04f:.018f);
    t->settle=yaw_ok && distance<=band && speed<max_speed ? t->settle+1:0;
    if(!yaw_ok || distance>(fast?.0035f:.00185f) || speed>=(fast?.030f:.016f) || !t->slow_wheels)
        t->quiet=0;
    else {
        if(!t->quiet) { t->quiet_error=e; t->quiet_speed=v; }
        else {
            t->quiet_error=add(t->quiet_error,mul(diff(e,t->quiet_error),.25f));
            t->quiet_speed=add(t->quiet_speed,mul(diff(v,t->quiet_speed),.25f));
        }
        if(t->quiet<6) ++t->quiet;
    }
    return t->settle>=(fast?3:6) || (t->quiet>=(fast?4:6) &&
        norm(t->quiet_error.x,t->quiet_error.y)<=band &&
        norm(t->quiet_speed.x,t->quiet_speed.y)<max_speed);
}

uint8_t traj_tick(trajectory_t *t,vec3 q,vec3 speed,float dt,uint32_t now)
{
    if(t->state!=T_RUNNING) return 0;
    if(now-t->pulse_ms>RK_LINK_TIMEOUT_MS) { traj_halt(t,TE_LEASE); return 0; }
    if(now-t->start_ms>traj_frame(t)->timeout_ms) { traj_halt(t,TE_TIMEOUT); return 0; }
    t->elapsed+=dt;
    const traj_seg_t *s=t->seg+t->index;
    /* A 10 ms release can cross several very short rolling splines.
     * Each iteration consumes one committed segment (at most 24). */
    while(t->elapsed>=t->law.total) {
        uint8_t rolling=(s->flags&ROLLING_EXIT) && s->v_final>0;
        if(rolling || dwell(t,s,q,speed)) {
            if(!(s->flags&PURE_TURN)) t->completed+=t->law.length;
            t->ref.s=0;
            if(t->index+1>=traj_frame(t)->count) { t->state=T_DONE; return 0; }
            t->elapsed=rolling ? t->elapsed-t->law.total:0;
            ++t->index; ++s;
            t->quiet=t->settle=0;
            select_plan(t);
        } else break;
    }
    traj_ref_t *r=&t->ref;
    float v,x=scurve_eval(&t->law,t->elapsed,&v);
    r->u=parameter(t,x);
    vec3 d,dd;
    hermite(s,r->u,&r->pos,&d,&dd);
    if(s->flags&PURE_TURN) {
        r->s=r->curvature=0;
        r->tangent=rotate((vec3){1,0,0},s->a_yaw);
        /* The S-curve already integrates angular speed. Applying the
         * cubic yaw law again would multiply its midpoint speed by 1.5. */
        r->pos.w=s->a_yaw+copysignf(x,s->sweep);
        r->vel=(vec3){0,0,copysignf(v,s->sweep)};
    } else {
        float g=norm(d.x,d.y);
        if(g<1.e-6f) { traj_halt(t,TE_PATH); return 0; }
        r->s=x;
        r->tangent=(vec3){d.x/g,d.y/g,0};
        r->curvature=(d.x*dd.y-d.y*dd.x)/(g*g*g);
        r->vel=rotate((vec3){d.x*v/g,d.y*v/g,d.w*v/g},-r->pos.w);
    }
    t->cte=(q.y-r->pos.y)*r->tangent.x-(q.x-r->pos.x)*r->tangent.y;
    t->yaw_err=wrap(r->pos.w-q.w);
    return 1;
}
