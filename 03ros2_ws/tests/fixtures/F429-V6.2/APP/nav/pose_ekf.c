#include "nav/motion.h"
#include <string.h>

/* A scalar update with the optimal K reduces the Joseph identity to a
 * symmetric rank-one downdate. On the observed row use K*R directly:
 * no subtractive cancellation when an accurate OPS sample dominates. */
static inline __attribute__((always_inline)) void scalar_update(pose_ekf_t *e,unsigned i,float nu,float r)
{
    float (*p)[6]=e->P;
    const float inv=1.f/(p[i][i]+r);
    /* The pivot row remains untouched until the last pass. */
    for(unsigned j=0;j<6;++j) {
        float k=p[i][j]*inv;
        e->x[j]+=k*nu;
        if(j==i) continue;
        p[j][j]-=k*p[i][j];
        for(unsigned l=j+1;l<6;++l)
            if(l!=i) p[l][j]=p[j][l]=p[j][l]-k*p[i][l];
    }
    for(unsigned j=0;j<6;j++) {
        p[i][j]*=inv*r;
        p[j][i]=p[i][j];
    }
}

/* The wheel gain has only two nonzero rows. Evaluate the same Joseph
 * expression on that block and its off-diagonal cross terms explicitly.
 * Read P[:,i] before modifying the two rows, and never store into Pcc or xc. */
static void schmidt_velocity(pose_ekf_t *e,unsigned i,float nu,float r)
{
    float (*p)[6]=e->P;
    float pii=p[i][i], a=p[3][i], b=p[4][i];
    float inv=1.f/(pii+r), kx=a*inv, ky=b*inv;
    float left_x=a-kx*pii, left_y=b-ky*pii;
    e->x[3]+=kx*nu;
    e->x[4]+=ky*nu;
    for (unsigned j=0;j<6;j++) {
        if (j==3 || j==4) continue;
        float w=p[j][i];
        p[j][3]=p[3][j]=p[j][3]-w*kx;
        p[j][4]=p[4][j]=p[j][4]-w*ky;
    }
    p[3][3]=(p[3][3]-kx*a)-left_x*kx+r*kx*kx;
    p[3][4]=p[4][3]=(p[3][4]-kx*b)-left_x*ky+r*kx*ky;
    p[4][4]=(p[4][4]-ky*b)-left_y*ky+r*ky*ky;
}

/* Position in the scaled OPS world, velocity in the rotating body frame.
 * Sparse FPF' costs two 6-column passes. The exact CWNA block is expressed
 * in mixed coordinates: Qpv uses the final body-to-world rotation. */
void pose_predict(pose_ekf_t *e,float dt,float rate,vec3 sent,uint8_t drive)
{
    float (*p)[6]=e->P,tmp[5][6],*x=e->x;
    float da=rate*dt,c=1,s=0,c0=1,s0=0;
    if(da!=0.f) { c=cosf(da); s=sinf(da); }
    float psi_body=x[2]+e->yaw_offset_rad;
    if(psi_body!=0.f) { c0=cosf(psi_body); s0=sinf(psi_body); }
    float c1=c*c0-s*s0,s1=c*s0+s*c0;
    /* Exact same single-precision lag gain for the usual 100 Hz period. */
    float a=!drive ? 0.f : (dt==10*.001f ? 0.0689372203f : 1.f-expf(-dt/.14f));
    float u=(1.f-.5f*a)*dt,v=.5f*a*dt;
    float dx=c0*(x[3]*u+sent.x*v)-s0*(x[4]*u+sent.y*v);
    float dy=s0*(x[3]*u+sent.x*v)+c0*(x[4]*u+sent.y*v);
    float vx=x[3]+a*(sent.x-x[3]),vy=x[4]+a*(sent.y-x[4]);
    x[0]+=dx; x[1]+=dy; x[2]=wrap(x[2]+da);
    x[3]=c*vx+s*vy; x[4]=c*vy-s*vx;
    float b=e->gyro ? -dt:0,fc=c0*u,fs=s0*u,vc=c*(1-a),vs=s*(1-a);
    float bx=x[4]*b,by=-x[3]*b;
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for(unsigned j=0;j<6;j++) {
        tmp[0][j]=p[0][j]-dy*p[2][j]+fc*p[3][j]-fs*p[4][j];
        tmp[1][j]=p[1][j]+dx*p[2][j]+fs*p[3][j]+fc*p[4][j];
        tmp[2][j]=p[2][j]+b*p[5][j];
        tmp[3][j]=vc*p[3][j]+vs*p[4][j]+bx*p[5][j];
        tmp[4][j]=vc*p[4][j]-vs*p[3][j]+by*p[5][j];
    }
    /* Form only the upper triangle of (FP)F'. The bias row of F is
     * the identity, so the final column needs no products at all. */
#if defined(__clang__)
#pragma clang loop unroll(full)
#endif
    for(unsigned j=0;j<5;j++) {
        const float *t=tmp[j];
        if(!j) p[0][0]=t[0]-dy*t[2]+fc*t[3]-fs*t[4];
        if(j<=1) p[j][1]=t[1]+dx*t[2]+fs*t[3]+fc*t[4];
        if(j<=2) p[j][2]=t[2]+b*t[5];
        if(j<=3) p[j][3]=vc*t[3]+vs*t[4]+bx*t[5];
        p[j][4]=vc*t[4]-vs*t[3]+by*t[5];
        p[5][j]=p[j][5]=t[5];
        for(unsigned l=j+1;l<5;l++) p[l][j]=p[j][l];
    }
    float qv=2.25f*dt,qp=qv*dt*dt*(1.f/3.f),qm=qv*dt*.5f;
    p[0][0]+=qp; p[1][1]+=qp;
    p[3][3]+=qv; p[4][4]+=qv;
    p[0][3]+=qm*c1; p[3][0]=p[0][3];
    p[0][4]-=qm*s1; p[4][0]=p[0][4];
    p[1][3]+=qm*s1; p[3][1]=p[1][3];
    p[1][4]+=qm*c1; p[4][1]=p[1][4];
    p[2][2]+=(e->gyro?3.6e-5f:.03f)*dt;
    p[5][5]+=1.225e-7f*dt;
}

static void anchor(pose_ekf_t *e,vec3 m)
{
    float variance=e->valid?e->P[5][5]:3.0461742e-4f;
    if(!e->valid) e->x[5]=0;
    memset(e->P,0,sizeof(e->P));
    e->P[0][0]=e->P[1][1]=1.e-6f;
    e->P[2][2]=3.e-6f;
    e->P[3][3]=e->P[4][4]=.0036f;
    e->P[5][5]=variance;
    e->x[0]=m.x; e->x[1]=m.y; e->x[2]=m.w;
    e->x[3]=e->x[4]=e->w=0;
    e->valid=e->reset=1;
    e->fused=e->slip=0;
}

uint8_t pose_sample(pose_ekf_t *e,const ops_sample_t *s,vec3 sent,uint8_t drive,uint8_t cutover)
{
    const ops_pose_t *m=&s->pose;
    vec3 z={m->x_cmm*1.e-5f*s->sx,m->y_cmm*1.e-5f*s->sy,wrap(m->yaw_mdeg*(RAD*.001f))};
    uint32_t delta=m->tick_ms-e->tick;
    pose_ekf_t next=*e;
    next.yaw_offset_rad=s->yaw_offset_rad;
    next.reset=0;
    next.gyro=(m->flags&8U) && m->imu_age_ms<=60;
    if(!next.valid || next.epoch!=m->epoch_id || next.scale_id!=s->scale_id) {
        anchor(&next,z);
        next.epoch=m->epoch_id;
        next.scale_id=s->scale_id;
    } else if(cutover) {
        /* A second new-epoch packet in the SAME control release cannot
         * rewrite the preserved bias or produce a nonzero reset pulse. */
        if((int32_t)delta<=0 || norm(z.x-next.x[0],z.y-next.x[1])>.02f ||
           fabsf(wrap(z.w-next.x[2]))>.06f) { ++e->hard; return 0; }
        anchor(&next,z);
    } else {
        if(!delta || (int32_t)delta<0) return 0;
        float dt=delta*.001f;
        if(delta>120) {
            /* A long outage destroys velocity observability. Only re-anchor
             * near the previous estimate. Larger changes require an epoch. */
            if(norm(z.x-next.x[0],z.y-next.x[1])>.02f || fabsf(wrap(z.w-next.x[2]))>.06f) {
                ++e->hard;
                return 0;
            }
            anchor(&next,z);
        } else {
            next.w=next.gyro ? m->gz_cdps*(RAD*.01f)-next.x[5]:sent.w;
            pose_predict(&next,dt,next.w,sent,drive);
            float (*p)[6]=next.P;
            float dx=z.x-next.x[0],dy=z.y-next.x[1],da=wrap(z.w-next.x[2]);
            float rv=2.5e-7f,ra=5.e-7f;
            float a=p[0][0]+rv,b=p[0][1],d=p[1][1]+rv;
            float nis=(d*dx*dx+a*dy*dy-2*b*dx*dy)/(a*d-b*b)+da*da/(p[2][2]+ra);
            if(!(nis<49.f) || dx*dx+dy*dy>sq(.009f+1.7f*dt) || fabsf(da)>.04f+5.f*dt) {
                ++e->hard;
                return 0;
            }
            float ry=rv;
            if(nis>11.345f) {
                /* Inflate innovation variance, not just tiny encoder noise.
                 * Preserve a continuous gain at the 99% gate. */
                float excess=sq(nis/11.345f)-1.f;
                rv+=excess*a; ry+=excess*d; ra+=excess*(p[2][2]+ra);
                ++next.soft;
            }
            scalar_update(&next,0,dx,rv);
            scalar_update(&next,1,z.y-next.x[1],ry);
            scalar_update(&next,2,wrap(z.w-next.x[2]),ra);
            next.x[2]=wrap(next.x[2]);
            next.x[5]=clip(next.x[5],-.05f,.05f);
        }
    }
    ++next.accepted;
    *e=next;
    e->tick=m->tick_ms;
    e->stamp=s->rx_ms;
    return 1;
}

void pose_ekf_wheel_update(pose_ekf_t *e,const float wheels[4],const wheel_rls_t *r)
{
    e->slip=e->fused=0;
    if(!e->valid || e->reset) return;
    float residual;
    vec3 v=wheel_body(wheels,r,&residual);
    if(!(residual<.045f)) { e->slip=1; return; }
    float scale=1.f+4.f*sq(residual/.035f);
    for(unsigned i=3;i<=4;i++) {
        float nu=(i==3?v.x:v.y)-e->x[i];
        float var=sq(.042f*scale);
        float d=fabsf(nu)/sqrtf(e->P[i][i]+var);
        if(!(d<3.f)) { e->slip=1; continue; }
        if(d>1.5f) var*=d/1.5f*sq(1.5f/(3.f-d));
        schmidt_velocity(e,i,nu,var);
        e->fused=1;
    }
}
