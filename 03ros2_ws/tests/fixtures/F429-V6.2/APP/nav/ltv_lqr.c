#include "nav/tracker.h"

/* Forecast by replaying the newest fully synchronized groups in time order.
 * 'sent' is the inverse of the observed applied vector, never the setpoint. */
vec3 smith_predict(smith_t *hist,vec3 q,vec3 sent,float delay)
{
    hist->head=(uint8_t)((hist->head+7U)&7U);
    hist->samples[hist->head]=sent;
    if(hist->count<8) ++hist->count;
    delay=clip(delay,0,.080f);
    for(int i=7;i>=0;i--) {
        float t=clip(delay-.010f*i,0,.010f);
        if(t<=0) continue;
        unsigned age=i<hist->count ? (unsigned)i:hist->count-1U;
        vec3 v=mul(hist->samples[(hist->head+age)&7U],t);
        if(v.x==0.f && v.y==0.f) q.w+=v.w;
        else q=add(q,rotate(v,q.w+.5f*v.w));
    }
    q.w=wrap(q.w);
    return q;
}

/* Discrete body tracking error linearization in (x, y, L*yaw).
 * A = [1 r a; -r 1 b; 0 0 1], B = dt I, R = I.
 * H=P(I+dt^2 P)^-1. Exploit symmetry but retain all six coefficients. */
vec3 ltv_lqr(riccati_t *p,const traj_ref_t *ref,vec3 predict,float dt)
{
    if(!p->xx) *p=(dt<.015f) ? (riccati_t){650,0,0,700,0,550} : (riccati_t){325,0,0,325,0,280};
    float r=dt*ref->vel.w,a=-dt*ref->vel.y/ARM_M,b=dt*ref->vel.x/ARM_M,d=dt*dt;
    float xx=0,xy=0,xw=0,yy=0,yw=0,ww=0;
    for(unsigned i=0;i<4;i++) {
        float u=1+d*p->xx,v=d*p->xy,w=d*p->xw,k=1+d*p->yy,l=d*p->yw,m=1+d*p->ww;
        float e=k*m-l*l,f=w*l-v*m,g=v*l-w*k,h=u*m-w*w,j=v*w-u*l,z=u*k-v*v;
        float inv=1.f/(u*e+v*f+w*g);
        xx=(p->xx*e+p->xy*f+p->xw*g)*inv;
        xy=(p->xx*f+p->xy*h+p->xw*j)*inv;
        xw=(p->xx*g+p->xy*j+p->xw*z)*inv;
        yy=(p->xy*f+p->yy*h+p->yw*j)*inv;
        yw=(p->xy*g+p->yy*j+p->yw*z)*inv;
        ww=(p->xw*g+p->yw*j+p->ww*z)*inv;
        float ax=xx*a+xy*b+xw,ay=xy*a+yy*b+yw;
        p->xx=42.25f+xx+r*(r*yy-2*xy);
        p->xy=xy+r*(xx-yy-r*xy);
        p->yy=49.f+yy+r*(r*xx+2*xy);
        p->xw=ax-r*ay;
        p->yw=ay+r*ax;
        p->ww=30.25f+ww+a*(ax+xw)+b*(ay+yw);
    }
    vec3 error=rotate(diff(ref->pos,predict),-ref->pos.w);
    float ez=ARM_M*wrap(error.w),ex=error.x+r*error.y+a*ez,ey=error.y-r*error.x+b*ez;
    vec3 u={dt*(xx*ex+xy*ey+xw*ez),dt*(xy*ex+yy*ey+yw*ez),
            dt*(xw*ex+yw*ey+ww*ez)*(1.f/ARM_M)};
    return add(ref->vel,u);
}
