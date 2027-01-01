#include "chassis/drive.h"
#include <string.h>

void drive_reset(drive_t *d)
{
    memset(d,0,sizeof(*d));
    rls_reset(&d->rls);
}

void drive_idle(drive_t *d)
{
    d->gain=(riccati_t){0};
    d->history=(smith_t){0};
    d->adrc=(ladrc_t){0};
    d->output=(allocation_t){0};
    d->dock=(dock_check_t){0};
    d->fit.count=d->fit.head=d->fit.gyros=0;
    d->active=0;
}

vec3 drive_pose(const drive_t *d)
{
    return (vec3){d->ekf.x[0],d->ekf.x[1],d->ekf.x[2]};
}
vec3 drive_speed(const drive_t *d)
{
    return (vec3){d->ekf.x[3],d->ekf.x[4],d->ekf.w};
}

void drive_inputs(drive_t *d,const int16_t sent[4],const int16_t measured[4],uint32_t age)
{
    wheel_read(sent,d->cmd,0);
    wheel_read(measured,d->wheel,1);
    d->applied=wheel_body(d->cmd,&d->rls,0);
    d->observed=wheel_body(d->wheel,0,&d->residual);
    /* Four wheels are polled in turn. On a ramp the mixed-age vector
     * is not a simultaneous body velocity. Require a whole stable
     * refresh below the original 0.014 m/s change threshold and a
     * tighter 0.012 m/s roller residual on every one of the four beats. */
    vec3 delta=diff(d->observed,d->prior_wheel);
    if(age>60 || d->residual>=.012f ||
       fabsf(delta.x)+fabsf(delta.y)+ARM_M*fabsf(delta.w)>=.014f) d->stable=0;
    else if(d->stable<4) ++d->stable;
    d->age=age;
    d->changed=d->learn=0;
    d->ekf.fused=0;
}

/* A polled vector spans four releases. Match it to a 40 ms secant
 * (centre 20 ms ago) instead of the latest 10 ms (centre 5 ms ago).
 * Only consecutive, same-epoch fixes qualify. The instantaneous EKF
 * update and the synchronous-feedback identification path are unchanged. */
static void fit_poll(drive_t *d,const ops_sample_t *s,uint32_t dt)
{
    fit_window_t *f=&d->fit;
    const ops_pose_t *p=&s->pose;
    if(dt!=10U || d->changed || d->age>60) {
        f->head=f->count=f->gyros=0;
        d->learn=0;
    }
    fit_pose_t *old=&f->pose[f->head];
    if(!d->ekf.gyro) f->gyros=0;
    else if(f->gyros<4) ++f->gyros;
    if(f->count==4 && d->stable>=4 && d->age<=60 && !d->changed &&
       (fabsf(d->observed.x)>=.055f || fabsf(d->observed.y)>=.055f ||
        fabsf(d->observed.w)+fabsf(d->observed.x)>.09f)) {
        float a=old->yaw*(RAD*.001f), da=wrap(p->yaw_mdeg*(RAD*.001f)-a);
        float rate=25.f*da;
        if(f->gyros==4) {
            rate=d->ekf.w;
            for(unsigned k=1;k<4;k++) rate+=f->pose[(f->head-k)&3U].rate;
            rate*=.25f;
        }
        d->measurement=(vec3){(float)((int64_t)p->x_cmm-old->x)*s->sx*.00025f,
                              (float)((int64_t)p->y_cmm-old->y)*s->sy*.00025f,rate};
        d->observation_angle=-a-.5f*da-s->yaw_offset_rad;
        d->obs_stamp=s->rx_ms;
        d->learn=1;
    }
    *old=(fit_pose_t){p->x_cmm,p->y_cmm,p->yaw_mdeg,d->ekf.w};
    f->head=(f->head+1U)&3U;
    if(f->count<4) ++f->count;
}

/* ChassisTask is the sole estimator/controller writer. Publish only after
 * the new epoch and every delay/observer state have been reset together. */
uint8_t drive_sample(drive_t *d,const ops_sample_t *s)
{
    if(!pose_sample(&d->ekf,s,d->applied,d->active,d->changed)) return 0;
    uint32_t ms=s->pose.tick_ms-d->last.pose.tick_ms;
    if(d->age<10) d->fit.count=d->fit.head=d->fit.gyros=0;
    if(d->ekf.reset) {
        d->changed=1;
        if(d->path.state==T_RUNNING) traj_halt(&d->path,TE_EPOCH);
        drive_idle(d);
    } else if(d->age>=10) {
        fit_poll(d,s,ms);
    } else if(!d->changed && d->residual<.025f &&
              (fabsf(d->observed.x)>=.055f || fabsf(d->observed.y)>=.055f ||
               fabsf(d->observed.w)+fabsf(d->observed.x)>.09f)) {
        vec3 change=diff(d->observed,d->prior_wheel);
        /* Do not identify a varying transport delay as wheel efficiency. */
        if(ms>0 && ms<=30 && fabsf(change.x)+fabsf(change.y)+ARM_M*fabsf(change.w)<.014f) {
            float a=d->last.pose.yaw_mdeg*(RAD*.001f),b=s->pose.yaw_mdeg*(RAD*.001f);
            vec3 v={(float)((int64_t)s->pose.x_cmm-d->last.pose.x_cmm)*s->sx*1.e-5f,
                    (float)((int64_t)s->pose.y_cmm-d->last.pose.y_cmm)*s->sy*1.e-5f,wrap(b-a)};
            /* Only the newest pair is used. Defer its body rotation so
             * a four-packet batch needs just one trig pair for RLS. */
            d->observation_angle=-a-.5f*v.w-s->yaw_offset_rad;
            v=mul(v,1000.f/ms);
            if(d->ekf.gyro) v.w=d->ekf.w;
            d->learn=1;
            d->prior_wheel=d->observed;
            d->obs_stamp=s->rx_ms;
            /* Save the latest accepted observation for one RLS update/tick. */
            d->measurement=v;
        }
    }
    d->last=*s;
    return 1;
}

void drive_fuse(drive_t *d,uint32_t now)
{
    if(d->learn && now-d->obs_stamp<=30 && !d->changed)
        rls_update(&d->rls,d->observed,rotate(d->measurement,d->observation_angle),
                   d->residual,d->age<10U ? RLS_SYNC:RLS_POLLED);
    d->prior_wheel=d->observed;
    if(d->age<=60 && !d->changed && now-d->ekf.stamp<=60)
        pose_ekf_wheel_update(&d->ekf,d->wheel,&d->rls);
    else d->ekf.slip=d->age<=60 && d->residual>=.045f;
}

/* Bound the component toward a stopped endpoint before applying wheel
 * slew. Solve d >= v*T + v^2/(2a) along the approach. At the last knot
 * the lateral corridor alone cannot prevent longitudinal overshoot. */
static vec3 brake_endpoint(const trajectory_t *t,vec3 goal,vec3 q,vec3 measured,uint32_t rpm_age)
{
    const traj_seg_t *s=&t->seg[t->index];
    if((s->flags&PURE_TURN) || s->v_final>0) return goal;
    float dx=s->bx-q.x,dy=s->by-q.y;
    vec3 tangent=t->ref.tangent;
    float remaining=dx*tangent.x+dy*tangent.y;
    if(remaining>.68f || remaining<0) return goal;
    vec3 body=rotate(tangent,-q.w);
    float toward=dot(body,goal);
    if(toward<=0) return goal;
    /* Leave acceleration for yaw and transverse CBF corrections. */
    float decel=1.28f/(fabsf(body.x)+CHASSIS_SLIDE_RATIO*fabsf(body.y));
    /* Do not assume more braking than this segment's acceleration limit. */
    decel=fminf(decel,s->a_max);
    /* Coast at measured speed. Allow the 15 ms wheel pole plus half
     * a release for aligned RPM or the mean poll skew (0,10,20,30 ms)
     * for a staggered vector. No tail while stopped or receding. */
    float coast=rpm_age<10U ? .020f:.030f;
    remaining=fmaxf(0,remaining-coast*fmaxf(0,dot(body,measured)));
    /* A return also has a longitudinal barrier at the rear wall. */
    float reserve=((s->flags&ZONE_RETURN) ? .115f:.060f)*decel;
    float limit=sqrtf(reserve*reserve+2*decel*remaining)-reserve;
    return toward>limit ? add(goal,mul(body,limit-toward)):goal;
}

/* A short run of biased OPS fixes can pass both six-sample tests.
 * Only near a strict stop, compare measured displacement with wheel
 * travel. On disagreement >0.25 mm, corroborate with a rolling position
 * estimate advanced by wheel travel. Never feed this back into pose,
 * LQR or the barrier. A consistent stream retains the normal dwell. */
static uint8_t dock_disagrees(drive_t *d,vec3 pose,float dt)
{
    const trajectory_t *t=&d->path;
    const traj_seg_t *s=t->seg+t->index;
    dock_check_t *c=&d->dock;
    if(t->stale || t->elapsed==0 || s->v_final>0 || (s->flags&PURE_TURN) ||
       (traj_frame(t)->flags&TRAJ_FLAG_FAST_DOCK) ||
       norm(pose.x-s->bx,pose.y-s->by)>.012f || d->age>60 ||
       norm(d->observed.x,d->observed.y)>.040f) {
        c->count=c->hold=0;
        return 0;
    }
    vec3 delta=rotate(mul(d->observed,dt),pose.w);
    if(!c->count) c->mean=pose;
    else {
        vec3 err=diff(diff(pose,c->last),delta);
        if(norm(err.x,err.y)>.00025f) c->hold=20;
        else if(c->hold) --c->hold;
        vec3 moved=add(c->mean,delta);
        c->mean=add(moved,mul(diff(pose,moved),1.f/fminf(12.f,c->count+1.f)));
    }
    c->last=pose;
    if(c->count<16) ++c->count;
    /* A sub-quantum drift can evade every individual innovation check.
     * At a strict endpoint, six close OPS fixes at the outside of the
     * band must also agree with the position advanced by wheel travel.
     * Keep the 1.25 mm acceptance radius: a stationary, consistent
     * position at the boundary remains admissible. */
    if(c->hold) return c->count<16 || norm(c->mean.x-s->bx,c->mean.y-s->by)>.001f;
    return c->count>=6 && norm(pose.x-s->bx,pose.y-s->by)>.00110f &&
           norm(c->mean.x-s->bx,c->mean.y-s->by)>.00125f;
}

void drive_step(drive_t *d,vec3 manual,uint8_t enabled,uint32_t now,float dt)
{
    trajectory_t *t=&d->path;
    uint8_t auto_drive=t->state==T_RUNNING;
    uint32_t age=now-d->ekf.stamp;
    if(!enabled || (auto_drive && (!d->ekf.valid || age>80))) {
        if(auto_drive) traj_halt(t,enabled?TE_OPS:TE_ACTUATOR);
        drive_idle(d);
        return;
    }
    vec3 v=drive_speed(d),goal=manual;
    barrier_t walls[12];
    unsigned count=0;
    float gamma=0;
    vec3 predict=drive_pose(d),mapped=predict;
    if(auto_drive) {
        vec3 q=traj_map(traj_frame(t),predict);
        mapped=q;
        /* Never count the same OPS fix twice during a stop. A slow
         * independent wheel measurement qualifies the jitter filter. */
        uint8_t fresh=age<=30 && t->checked_stamp!=d->ekf.stamp;
        t->stale=!fresh;
        if(dock_disagrees(d,q,dt)) t->stale=1;
        if(t->stale) t->quiet=t->settle=0;
        t->checked_stamp=d->ekf.stamp;
        t->slow_wheels=fresh && d->age<=60 && d->residual<.025f &&
            norm(d->observed.x,d->observed.y)<.012f && fabsf(d->observed.w)<.03f;
        /* Reserve the alternate filter near the edge of the band for
         * validated noise. Otherwise six slow but receding samples can
         * meet the filtered limit even as the last position leaves it. */
        const traj_seg_t *end=t->seg+t->index;
        if(!(traj_frame(t)->flags&TRAJ_FLAG_FAST_DOCK) && !d->dock.hold &&
           norm(q.x-end->bx,q.y-end->by)>.00110f) t->slow_wheels=0;
        if(!traj_tick(t,q,v,dt,now)) { drive_idle(d); return; }
        /* Replay three groups plus observation age, bounded by eight slots. */
        predict=smith_predict(&d->history,q,d->applied,fminf(.080f,.030f+.001f*age));
        goal=ltv_lqr(&d->gain,&t->ref,predict,dt);
        count=corridor(t,predict,walls,&t->min_h);
        gamma=.01f*t->seg[t->index].gamma;
        /* Smooth the approach to a tight boundary. Keep the feedback term
         * directed toward the center, including during the final settle. */
        if(count && t->min_h<.009f && fabsf(t->cte)>.002f) {
            vec3 normal={-t->ref.tangent.y,t->ref.tangent.x,0};
            normal=rotate(normal,-predict.w);
            goal=add(goal,mul(normal,-1.2f*t->cte));
        }
        /* Near the departure walls, damp transverse and heading
         * corrections already in flight. Feed-forward along a rolling
         * curve is untouched. Use synchronized commands, not stale RPM. */
        if(t->seg[t->index].flags&ZONE_DEPART) {
            vec3 normal=rotate((vec3){-t->ref.tangent.y,t->ref.tangent.x,0},-predict.w);
            vec3 ref_v=rotate(t->ref.vel,wrap(t->ref.pos.w-predict.w));
            vec3 error=diff(d->applied,ref_v);
            goal=add(goal,mul(normal,-.62f*dot(normal,error)));
            goal.w-=.35f*error.w;
        }
    }
    goal=ladrc(&d->adrc,goal,v,d->applied,dt,d->ekf.valid && age<=60 && !d->changed);
    if(auto_drive) {
        float speed=norm(goal.x,goal.y);
        if(speed>traj_frame(t)->max_v) {
            float k=traj_frame(t)->max_v/speed;
            goal.x*=k; goal.y*=k;
        }
        goal.w=clip(goal.w,-traj_frame(t)->max_w,traj_frame(t)->max_w);
        goal=brake_endpoint(t,goal,mapped,v,d->age);
    }
    float trim=chassis_ccc(d->cmd,d->wheel,d->age);
    d->output=allocate(&d->rls,goal,d->cmd,trim,dt,walls,count,gamma);
    t->limits=d->output.limited|(d->output.cbf?4:0);
    if(d->output.infeasible) {
        traj_halt(t,TE_BARRIER);
        drive_idle(d);
        return;
    }
    d->active=1;
}
