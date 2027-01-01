#include "nav/tracker.h"
#define YAW_WEIGHT .36f
#define EPS 1.0e-6f

static vec3 cross(vec3 a,vec3 b)
{
    return (vec3){a.y*b.w-a.w*b.y,a.w*b.x-a.x*b.w,a.x*b.y-a.y*b.x};
}

/* Unique Euclidean projection in three variables. On each violated plane
 * recompute the 2-D optimum. A second active plane leaves an interval on
 * a line, whose endpoints are the possible third active constraints.
 * No allocation, iterative convergence threshold or external solver. */
int qp_project(const plane_t *p,unsigned n,vec3 target,vec3 *answer)
{
    vec3 x=target;
    for(unsigned i=0;i<n;i++) {
        vec3 a=p[i].a;
        if(dot(a,x)<=p[i].b+EPS) continue;
        float aa=dot(a,a);
        if(aa<1.e-12f) return 0;
        vec3 base=add(target,mul(a,(p[i].b-dot(a,target))/aa));
        x=base;
        for(unsigned j=0;j<i;j++) {
            vec3 b=p[j].a;
            if(dot(b,x)<=p[j].b+EPS) continue;
            vec3 tangent=diff(b,mul(a,dot(a,b)/aa));
            float tt=dot(tangent,tangent);
            if(tt<1.e-11f) return 0;
            vec3 line=add(base,mul(tangent,(p[j].b-dot(b,base))/tt));
            vec3 dir=cross(a,b);
            float lo=-1.e10f,hi=1.e10f;
            for(unsigned k=0;k<j;k++) {
                float denom=dot(dir,p[k].a),gap=p[k].b-dot(p[k].a,line);
                if(denom>1.e-8f) hi=fminf(hi,gap/denom);
                else if(denom< -1.e-8f) lo=fmaxf(lo,gap/denom);
                else if(gap< -EPS) return 0;
            }
            if(lo>hi+EPS) return 0;
            x=add(line,mul(dir,clip(0,lo,hi)));
        }
    }
    for(unsigned i=0;i<n;i++) if(!(dot(p[i].a,x)<=p[i].b+1.e-5f)) return 0;
    *answer=x;
    return 1;
}

/* Frenet section at the nearest point on the current cubic. Include the
 * change in its normal caused by motion along a curved centerline. */
unsigned corridor(const trajectory_t *t,vec3 q,barrier_t walls[12],float *min_h)
{
    const traj_seg_t *s=t->seg+t->index;
    *min_h=.32767f;
    if(!(s->flags&CBF_EN)) return 0;
    vec3 center=t->ref.pos,tan=t->ref.tangent;
    float k=t->ref.curvature;
    if(!(s->flags&PURE_TURN) && (fabsf(k)>.0001f ||
       fabsf(s->tax-s->tbx)+fabsf(s->tay-s->tby)>.00001f)) {
        float u=t->ref.u;
        vec3 d,dd;
        for(unsigned j=0;j<4;j++) {
            hermite(s,u,&center,&d,&dd);
            float x=center.x-q.x,y=center.y-q.y;
            float den=d.x*d.x+d.y*d.y+x*dd.x+y*dd.y;
            if(j==3 || den<1.e-10f) break;
            u=clip(u-(x*d.x+y*d.y)/den,0,1);
        }
        float l=fmaxf(1.e-6f,norm(d.x,d.y));
        tan=(vec3){d.x/l,d.y/l,0};
        k=u<=0 || u>=1 ? 0:(d.x*dd.y-d.y*dd.x)/(l*l*l);
    }
    float c=1,sn=0;
    if(q.w!=0) { c=cosf(q.w); sn=sinf(q.w); }
    float e=tan.x*(q.y-center.y)-tan.y*(q.x-center.x);
    vec3 tb=rot(tan,c,-sn),nb={-tb.y,tb.x,0};
    float scale=k/fmaxf(.15f,1-k*e);
    unsigned n=0;
    for(unsigned i=0;i<4;i++) {
        vec3 v={i&1?.145f:-.145f,i&2?.140f:-.140f,0};
        float lateral=e+dot(nb,v);
        vec3 g=diff(nb,mul(tb,scale*dot(tb,v)));
        g.w=nb.y*v.x-nb.x*v.y;
        walls[n++]=(barrier_t){g,(s->left-s->margin)*1.e-5f-lateral};
        walls[n++]=(barrier_t){mul(g,-1),(s->right-s->margin)*1.e-5f+lateral};
        if(s->flags&(ZONE_DEPART|ZONE_RETURN)) {
            /* Both start zones share y=0. A negative reserve at departure
             * only forbids motion deeper into the rear wall. */
            vec3 ng={-sn,-c,sn*v.y-c*v.x};
            float h=q.y+sn*v.x+c*v.y-s->margin*1.e-5f;
            if((s->flags&ZONE_DEPART) && h<0) h=0;
            walls[n++]=(barrier_t){ng,h};
        }
    }
    for(unsigned i=0;i<n;i++) *min_h=fminf(*min_h,walls[i].h);
    return n;
}

static plane_t plane(vec3 a,float b)
{
    a.w*=1.f/YAW_WEIGHT;
    return (plane_t){a,b};
}

static float ellipse(vec3 d)
{
    return sq(d.x*(1.f/1.95f))+sq(d.y*(1.f/1.35f))+sq(d.w*(1.f/7.4f));
}

allocation_t allocate(const wheel_rls_t *r,vec3 wanted,const float prev[4],float trim,
                      float dt,const barrier_t *walls,unsigned count,float gamma)
{
    allocation_t out={0};
    vec3 row[4];
    wheel_rows(r,row);
    float step=WHEEL_ACC*dt-.51f*CHASSIS_WHEEL_MPS_PER_X10;
    float room=WHEEL_MAX-fabsf(trim);
    float yaw=clip(wanted.w,-room*r->kw*(1.f/ARM_M),room*r->kw*(1.f/ARM_M));
    float fraction=1;
    for(unsigned i=0;i<4;i++) {
        float v=row[i].x*wanted.x+row[i].y*wanted.y;
        if(fabsf(v)>1.e-7f)
            fraction=fminf(fraction,(room-copysignf(1,v)*yaw*row[i].w)/fabsf(v));
    }
    fraction=fmaxf(0.f,fraction);
    vec3 prior=wheel_body(prev,r,0);
    float old_trim=(prev[0]+prev[1]-prev[2]-prev[3])*.25f;
    vec3 goal={wanted.x*fraction,wanted.y*fraction,yaw};
    vec3 delta=diff(goal,prior);
    float rate=ellipse(delta);
    float alpha=rate>dt*dt ? dt/sqrtf(rate):1.f;
    for(unsigned i=0;i<4;i++) {
        float change=dot(row[i],delta)+(i<2?1:-1)*(trim-old_trim);
        if(fabsf(change)>step) alpha=fminf(alpha,step/fabsf(change));
    }
    trim=old_trim+alpha*(trim-old_trim);
    goal=add(prior,mul(delta,alpha));
    out.limited=(fraction<1.f || alpha<1.f || yaw!=wanted.w);
    uint8_t active=0;
    for(unsigned i=0;i<count;i++)
        if(dot(walls[i].normal,goal)>gamma*walls[i].h+EPS) active=1;
    if(active) {
        plane_t p[32];
        unsigned n=0;
        for(unsigned i=0;i<4;i++) {
            float t=i<2?trim:-trim;
            p[n++]=plane(row[i],fminf(WHEEL_MAX,prev[i]+step)-t);
            p[n++]=plane(mul(row[i],-1),fminf(WHEEL_MAX,step-prev[i])+t);
        }
        for(unsigned i=0;i<count;i++)
            p[n++]=plane(walls[i].normal,gamma*walls[i].h);
        vec3 target={goal.x,goal.y,YAW_WEIGHT*goal.w},opt;
        out.cbf=1;
        for(;;) {
            if(!qp_project(p,n,target,&opt) || n>=32) {
                /* Safety dominates ordinary slew constraints. Re-solve
                 * against the absolute wheel polytope before declaring a fault. */
                for(unsigned j=0;j<4;j++) {
                    float t=j<2?trim:-trim;
                    p[2*j].b=WHEEL_MAX-t;
                    p[2*j+1].b=WHEEL_MAX+t;
                }
                if(!qp_project(p,8+count,target,&opt)) { out.infeasible=1; return out; }
                goal=(vec3){opt.x,opt.y,opt.w*(1.f/YAW_WEIGHT)};
                out.limited|=2;
                break;
            }
            goal=(vec3){opt.x,opt.y,opt.w*(1.f/YAW_WEIGHT)};
            vec3 d=diff(goal,prior);
            float dist=ellipse(d);
            if(dist<=dt*dt) break;
            /* The exact radial projection is admissible whenever the
             * intervening line also satisfies every linear constraint.
             * This avoids nearly parallel cuts at tangency to the ellipse. */
            vec3 bounded=add(prior,mul(d,dt/sqrtf(dist)));
            vec3 test={bounded.x,bounded.y,YAW_WEIGHT*bounded.w};
            unsigned j=0;
            for(;j<8+count;j++) if(dot(p[j].a,test)>p[j].b+EPS) break;
            if(j==8+count) { goal=bounded; break; }
            vec3 grad={d.x/sq(1.95f),d.y/sq(1.35f),d.w/sq(7.4f)};
            /* A raw ellipse gradient can be smaller than 0.003. Normalize
             * the supporting plane so the absolute QP tolerance cannot
             * swallow a whole cut and repeat it until the array fills. */
            float inv=1.f/sqrtf(dist);
            grad=mul(grad,inv);
            p[n++]=plane(grad,dot(grad,prior)+dt*(1.f-2.e-5f));
        }
    }
    static const int signs[]={CHASSIS_DIR_SIGN_0,CHASSIS_DIR_SIGN_1,CHASSIS_DIR_SIGN_2,CHASSIS_DIR_SIGN_3};
    for(unsigned i=0;i<4;i++) {
        float x=dot(row[i],goal)+(i<2?trim:-trim);
        out.rpm[i]=short_sat(clip(x,-WHEEL_MAX,WHEEL_MAX)*signs[i]*(1.f/CHASSIS_WHEEL_MPS_PER_X10));
    }
    out.result=goal; out.null=trim;
    return out;
}
