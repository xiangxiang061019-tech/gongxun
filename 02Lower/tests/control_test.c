#include "chassis/drive.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
static uint32_t seed=0x319fbe8c;
static float uniform(void)
{
    seed=1664525U*seed+1013904223U;
    return ((int32_t)(seed>>8)-8388608)*(1.f/8388608);
}
static float distance(vec3 a,vec3 b)
{
    vec3 d=diff(a,b);
    return sqrtf(dot(d,d));
}

/* Dense double-precision solve, independent of the six-scalar recurrence. */
static void lqr_test(void)
{
    riccati_t r={0};
    double P[3][3]={{325.,0,0},{0,325.,0},{0,0,280.}};
    double Q[3]={42.25,49.,30.25};
    float worst=0;
    for(int z=0;z<500;z++) {
        float dt=.02f+.004f*uniform();
        traj_ref_t ref={.pos={.2f*uniform(),.2f*uniform(),uniform()},
                        .vel={uniform(),uniform(),2*uniform()}};
        vec3 q={.1f*uniform(),.1f*uniform(),uniform()};
        vec3 out=ltv_lqr(&r,&ref,q,dt);
        double A[3][3]={{1,dt*ref.vel.w,-dt*ref.vel.y/.2246},
                        {-dt*ref.vel.w,1,dt*ref.vel.x/.2246},{0,0,1}};
        double K[3][3]={0};
        for(int it=0;it<4;it++) {
            double system[3][6]={0};
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) {
                system[i][j]=(i==j)+dt*dt*P[i][j];
                for(int k=0;k<3;k++) system[i][j+3]+=dt*P[i][k]*A[k][j];
            }
            for(int j=0;j<3;j++) {
                double pivot=system[j][j];
                assert(pivot>0);
                for(int l=0;l<6;l++) system[j][l]/=pivot;
                for(int i=0;i<3;i++) if(i!=j) {
                    double scalar=system[i][j];
                    for(int l=0;l<6;l++) system[i][l]-=scalar*system[j][l];
                }
            }
            double next[3][3]={0};
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) K[i][j]=system[i][j+3];
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) {
                next[i][j]=i==j?Q[i]:0;
                for(int k=0;k<3;k++) for(int l=0;l<3;l++)
                    next[i][j]+=A[k][i]*P[k][l]*(A[l][j]-dt*K[l][j]);
            }
            memcpy(P,next,sizeof P);
        }
        vec3 d=rotate(diff(ref.pos,q),-ref.pos.w);
        double ex[3]={d.x,d.y,.2246*wrap(d.w)},u[3]={ref.vel.x,ref.vel.y,ref.vel.w*.2246};
        for(int i=0;i<3;i++) for(int j=0;j<3;j++) u[i]+=K[i][j]*ex[j];
        worst=fmaxf(worst,distance(out,(vec3){u[0],u[1],u[2]/.2246}));
    }
    printf("LQR dense_reference=500 Riccati=2000 vector_error=%.8g\n",worst);
    assert(worst<.00005f && r.xy && r.xw && r.yw);
    smith_t h={0};
    smith_predict(&h,(vec3){0},(vec3){1,0,0},.02f);
    smith_predict(&h,(vec3){0},(vec3){2,0,0},.02f);
    vec3 p=smith_predict(&h,(vec3){0},(vec3){3,0,0},.05f);
    assert(fabsf(p.x-.08f)<1.e-6f);
    for(int i=4;i<=2000;i++) {
        float value=.001f*i;
        p=smith_predict(&h,(vec3){0},(vec3){0,value,0},.080f);
        if(i>=11) assert(fabsf(p.y-.01f*(8*value-.028f))<1.e-6f);
    }
    unsigned library_differences=0;
    for(int i=-32770;i<32770;i++) {
        float mid=(float)i+.5f;
        float nbrs[]={nextafterf(mid,-INFINITY),mid,nextafterf(mid,INFINITY)};
        for(unsigned j=0;j<3;j++) {
            double x=nbrs[j];
            int ref=x< -32768 ? -32768 : x>32767 ? 32767 :(int)(x<0 ? ceil(x-.5):floor(x+.5));
            assert(short_sat(nbrs[j])==ref);
            library_differences+=lroundf(clip(nbrs[j],-32768,32767))!=ref;
        }
    }
    assert(short_sat(NAN)==0 && short_sat(INFINITY)==32767 && short_sat(-INFINITY)==-32768);
    printf("PASS Smith circular history 2000, signed telemetry rounding boundaries 196620, libm differences=%u\n",library_differences);
}

static void qp_test(void)
{
    float worst=0;
    for(int n=0;n<6000;n++) {
        vec3 solution={uniform(),uniform(),uniform()},wanted=solution;
        float z=uniform()*PI_F,theta=uniform()*1.55f;
        vec3 basis[]={{cosf(z),sinf(z),0},
            {-sinf(z)*cosf(theta),cosf(z)*cosf(theta),sinf(theta)},
            {sinf(z)*sinf(theta),-cosf(z)*sinf(theta),cosf(theta)}};
        plane_t p[12];
        /* Known KKT point: primal feasible, positive active multipliers,
         * all other planes strict. Shuffle to exercise re-entry. */
        int active=n%3+1;
        for(int j=0;j<12;j++) {
            vec3 a=j<active?basis[j]:(vec3){uniform(),uniform(),uniform()};
            if(j<active) wanted=add(wanted,mul(a,.6f+.5f*uniform()));
            p[j]=(plane_t){a,dot(a,solution)+(j<active?0:.22f+.21f*uniform())};
            int k=seed%(j+1);
            plane_t s=p[j];p[j]=p[k];p[k]=s;
        }
        vec3 out;
        if(!qp_project(p,12,wanted,&out)) { fprintf(stderr,"KKT %d\n",n); abort(); }
        worst=fmaxf(worst,distance(out,solution));
    }
    plane_t no[]={{{1,0,0},-.1f},{{-1,0,0},-.1f}};
    vec3 answer;
    assert(!qp_project(no,2,(vec3){0},&answer));
    printf("QP known_KKT=6000 impossible=1 max_error=%.8g\n",worst);
    assert(worst<.00005f);
}

/* Differentiate the four actual corner distances in world coordinates.
 * The wall inequality uses minus the directional derivative in body axes. */
static void cbf_test(void)
{
    trajectory_t t={0};
    traj_seg_t *s=t.seg;
    *s=(traj_seg_t){.ax=.3f,.ay=.5f,.bx=1.3f,.by=.5f,.tax=1,.tbx=1,
       .tay=.37f,.tby=-.37f,.left=18000,.right=19600,.margin=200,.flags=CBF_EN};
    barrier_t walls[12],plus[12],minus[12];
    float h,b,worst=0;
    for(int k=0;k<200;k++) {
        vec3 d,dd; float u=.5f+.34f*uniform();
        hermite(s,u,&t.ref.pos,&d,&dd);
        t.ref.u=u;
        t.ref.tangent=mul(d,1/norm(d.x,d.y));
        vec3 q=add(t.ref.pos,(vec3){.005f*uniform(),.01f*uniform(),PI_F*uniform()});
        vec3 v={uniform(),uniform(),uniform()};
        const float eps=.001f;
        vec3 dq=mul(rotate(v,q.w),eps);
        assert(corridor(&t,q,walls,&h)==8);
        corridor(&t,add(q,dq),plus,&b); corridor(&t,diff(q,dq),minus,&b);
        for(int i=0;i<8;i++) {
            float diff=(plus[i].h-minus[i].h)/(2*eps);
            worst=fmaxf(worst,fabsf(diff+dot(v,walls[i].normal)));
        }
    }
    assert(worst<.00045f);
    s->tay=s->tby=0; t.ref.pos=(vec3){.4f,.5f,0};t.ref.tangent=(vec3){1,0,0};
    s->left=s->right=14200;
    vec3 q={.4f,.501f,0};
    unsigned n=corridor(&t,q,walls,&h);
    assert(fabsf(h+.001f)<1.e-6f);
    wheel_rls_t r; rls_reset(&r);
    float prev[4]={0};
    allocation_t a=allocate(&r,(vec3){.5f,.1f,0},prev,0,.02f,walls,n,5);
    assert(a.cbf && !a.infeasible && a.result.y<-.0049f);
    for(unsigned i=0;i<n;i++) assert(dot(a.result,walls[i].normal)<=5*walls[i].h+.00001f);
    s->flags=CBF_EN|ZONE_DEPART;
    t.ref.pos=(vec3){.5f,.1455f,PI_F/2}; t.ref.tangent=(vec3){0,1,0};
    n=corridor(&t,t.ref.pos,walls,&h);
    assert(n==12 && h>=-1.e-6f);
    a=allocate(&r,(vec3){.1f,0,0},prev,0,.02f,walls,n,5);
    assert(!a.infeasible && a.result.x>0);
    a=allocate(&r,(vec3){-.1f,0,0},prev,0,.02f,walls,n,5);
    assert(a.cbf && a.result.x>=-1.e-6f);
    printf("CBF gradients=1600 max_error=%.8g jitter_1mm=RECENTER zone_depart=OUTWARD_ONLY\n",worst);
}
static void limits_test(void)
{
    float p[]={.30f,.40f,.10f,.20f},w[]={.29f,.39f,.11f,.21f};
    float trim=chassis_ccc(p,w,60);
    assert(fabsf(trim-.0024f)<1.e-7f && !chassis_ccc(p,w,61));
    float v[]={trim,trim,-trim,-trim};
    assert(distance(wheel_body(v,0,0),(vec3){0})<1.e-8f);
    ladrc_t a={0};
    vec3 cmd=ladrc(&a,(vec3){1,0,0},(vec3){0},(vec3){0},.02f,1);
    assert(fabsf(cmd.w-2.1f*CHASSIS_CG_YAW_AX)<1.e-7f);
    assert(fabsf(cmd.y-2.1f*CHASSIS_CG_SIDE_AX)<1.e-7f);
    assert(a.ready); ladrc(&a,cmd,cmd,cmd,.02f,0);assert(!a.ready);
    wheel_rls_t r; rls_reset(&r);
    float prev[4]={0};
    unsigned limited=0;
    for(int i=0;i<4000;i++) {
        vec3 wanted={2*uniform(),2*uniform(),5*uniform()};
        vec3 old=wheel_body(prev,&r,0);
        allocation_t z=allocate(&r,wanted,prev,.012f*uniform(),.02f,NULL,0,0);
        assert(!z.infeasible && !z.cbf);
        if(z.limited) ++limited;
        vec3 d=diff(z.result,old);
        assert(sq(d.x/1.95f)+sq(d.y/1.35f)+sq(d.w/7.4f)<=.0004001f);
        float next[4]; wheel_read(z.rpm,next,0);
        for(int j=0;j<4;j++) {
            assert(abs(z.rpm[j])<=2800);
            assert(fabsf(next[j]-prev[j])<=WHEEL_ACC*.02f+.000001f);
        }
        memcpy(prev,next,sizeof next);
    }
    printf("PASS LESO_CG/CCC=60ms ellipse=4000 limited=%u\n",limited);
}

static void spline_test(void)
{
    for(int i=0;i<200;i++) {
        s_curve_t p;
        float len=.5f+.495f*uniform(),v0=i&1?.02f:0,vf=i&2?.02f:0;
        assert(scurve_plan(&p,len,v0,.6f,vf,1.2f));
        float x=0,v=0,last=v0;
        for(int k=0;k<=200;k++) {
            float y=scurve_eval(&p,p.total*k/200,&v);
            assert(y>=x-1.e-6f && v>=-.00001f && v<=.60001f);
            assert(fabsf(v-last)<=1.2f*p.total/200+.00001f);
            x=y;last=v;
        }
        assert(fabsf(x-len)<1.e-6f && fabsf(v-vf)<1.e-6f);
    }
    trajectory_t t={0};
    traj_begin_t b={.count=2,.token=101,.timeout_ms=5000,.x_sign=1,.y_sign=1,.yaw_sign=1,.max_v=.7f,.max_w=3};
    traj_seg_t first={.sub=1,.token=101,.flags=ROLLING_EXIT,.tax=.5f,.bx=.5f,.tbx=.5f,
        .length=.5f,.v_peak=.48f,.v_final=.25f,.a_max=1};
    traj_seg_t last=first;
    last.ax=.5f;last.idx=1;last.bx=1;last.v_init=.25f;last.v_final=0;last.flags=0;
#define UP(item) traj_upload(&t,(const uint8_t*)&item,sizeof(item),0)
    assert(UP(b)==ACK_OK);
    assert(UP(last)==BAD_PARAM && UP(first)==ACK_OK);
    last.tby=.05f;
    assert(UP(last)==BAD_PARAM); /* mismatch second arc derivative */
    last.tby=0;last.sweep=.1f;last.b_yaw=.1f;
    assert(UP(last)==BAD_PARAM);
    last.sweep=0;last.b_yaw=0;last.tax=NAN;
    assert(UP(last)==BAD_PARAM);
    last.tax=.5f;assert(UP(last)==ACK_OK);
    uint16_t crc=r1_crc(r1_crc(r1_crc(65535,&b,sizeof b),&first,sizeof first),&last,sizeof last);
    traj_commit_t end={2,0,(uint16_t)~crc,b.token};
    assert(UP(end)==CRC_FAIL);end.crc=crc;assert(UP(end)==ACK_OK);
    traj_ctrl_t c={.action=1,.token=101};
    assert(traj_action(&t,&c,(vec3){.1f,0,0},0,0)==BAD_STATE);
    assert(!traj_action(&t,&c,(vec3){0},0,0));
    t.elapsed=t.law.total-.01f;
    assert(traj_tick(&t,(vec3){.5f,0,0},(vec3){.25f,0,0},.02f,20));
    assert(t.index==1 && t.ref.vel.x>=.25f && t.ref.vel.x<=.252f && t.ref.pos.x>.5f);
    assert(!traj_tick(&t,(vec3){0},(vec3){0},.02f,201) && t.err==TE_LEASE);
    c=(traj_ctrl_t){.action=4,.timeout_ms=2000,.token=102,.dx=100,.vmax=100};
    vec3 q={.5f,.4f,PI_F/2};
    assert(!traj_action(&t,&c,q,100,1));
    assert(fabsf(t.seg[0].by-.41f)<1.e-6f && fabsf(t.seg[0].bx-.50f)<1.e-6f);
    traj_halt(&t,0);
    c.mode=1;c.dyaw=500;c.vmax=0;c.wmax=1000;
    assert(traj_action(&t,&c,q,100,1)==BAD_PARAM);
    c.dx=0;
    assert(!traj_action(&t,&c,q,100,1) && (t.seg[0].flags&PURE_TURN));
    traj_halt(&t,0);
    c.mode=2;c.dyaw=0;c.dx=100;c.vmax=100;
    assert(!traj_action(&t,&c,q,100,1) && fabsf(t.seg[0].bx-.51f)<1.e-6f);
    assert(traj_tick(&t,q,(vec3){0},.02f,120));
    t.pulse_ms=2200;
    assert(!traj_tick(&t,q,(vec3){0},.02f,2201) && t.err==TE_TIMEOUT);
    printf("PASS Scurve=200 C2 roll/CRC/NaN/lease/timeout NUDGE body/yaw/map\n");
}
static void patch_limits(void)
{
    unsigned negative=0;
    float least=1.f;
    for(unsigned i=0;i<2000;i++) {
        wheel_rls_t r;
        rls_reset(&r);
        r.kw=1.f+.17f*uniform();
        float trim=.10f*uniform(),room=WHEEL_MAX-fabsf(trim);
        float yaw=copysignf(2.f*room*r.kw/ARM_M,uniform());
        float x=copysignf(1.1e-7f+1.e-6f*fabsf(uniform()),uniform());
        vec3 rows[4]; wheel_rows(&r,rows);
        float raw=1.f,sat=copysignf(room*r.kw*(1.f/ARM_M),yaw);
        for(unsigned j=0;j<4;j++) {
            float v=rows[j].x*x;
            if(fabsf(v)>1.e-7f)
                raw=fminf(raw,(room-copysignf(1.f,v)*sat*rows[j].w)/fabsf(v));
        }
        negative+=raw<0; least=fminf(least,raw);
        /* No walls, prior zero. With an inactive slew bound the returned
         * x/requested x is exactly the allocator's translation fraction. */
        for(unsigned real=0;real<2;real++) {
            allocation_t a=allocate(&r,(vec3){x,0,yaw},(float[4]){0},trim,real?.02f:5.f,NULL,0,0);
            float f=a.result.x/x;
            assert(isfinite(f) && f>=0.f && f<=1.f && !a.infeasible);
            if(!real) assert(fabsf(f-fmaxf(raw,0.f))<2.e-6f);
        }
    }
    assert(negative>0);
    printf("V6.1 fraction cases=2000 pre-clamp_negative=%u raw_min=%.6f reversals=0\n",negative,least);
    trajectory_t t={0};
    traj_begin_t b={.count=1,.token=7,.timeout_ms=6000,.x_sign=1,.y_sign=1,.yaw_sign=1,
        .max_v=.40f,.max_w=2,.tx=1.2f,.ty=-.6f,.ox=.04f,.oy=.03f,.angle=.33f,.yaw_offset=-.05f};
    assert(!traj_upload(&t,(uint8_t*)&b,sizeof b,0));
    vec3 q={.1f,.2f,.3f},mapped=traj_map(&b,q);
    for(unsigned m=0;m<3;m++) {
        traj_ctrl_t c={.action=4,.mode=m,.timeout_ms=9000,.token=100+m,.dx=m==1?0:100,.vmax=100,
            .dyaw=m==1?9000:0,.wmax=6000};
        assert(!traj_action(&t,&c,q,100,1) && !memcmp(&t.head,&b,sizeof b));
        assert(traj_frame(&t)->token==c.token && traj_frame(&t)->count==1);
        if(m==1) {
            float v; scurve_eval(&t.law,t.law.total*.5f,&v);
            assert(fabsf(v-60.f*RAD)<.0001f);
              assert(traj_tick(&t,q,(vec3){0},t.law.total*.5f,100));
              assert(fabsf(t.ref.vel.w-v)<.00001f && fabsf(t.ref.pos.w-q.w-45*RAD)<.00001f);
        }
        if(m==2) assert(fabsf(t.seg[0].ax-mapped.x)<1.e-6f &&
            fabsf(t.seg[0].by-mapped.y)<1.e-6f && fabsf(t.seg[0].a_yaw-mapped.w)<1.e-6f);
        traj_halt(&t,0);
    }
    assert(!traj_upload(&t,(uint8_t*)&b,sizeof b,0) && traj_frame(&t)==&t.head);
    for(int sign=-1;sign<=1;sign+=2) {
        b.max_w=60.f*RAD;
        assert(!traj_upload(&t,(uint8_t*)&b,sizeof b,0));
        traj_seg_t turn={.sub=1,.token=7,.flags=PURE_TURN,.sweep=sign*PI_F/2,.b_yaw=sign*PI_F/2,
            .v_peak=1.8f,.a_max=3.f};
        assert(!traj_upload(&t,(uint8_t*)&turn,sizeof turn,0));
        traj_commit_t done={2,0,t.crc,b.token};
        assert(!traj_upload(&t,(uint8_t*)&done,sizeof done,0));
        traj_ctrl_t go={.action=1,.token=b.token};
        vec3 start=rotate((vec3){-b.tx,-b.ty,0},-b.angle);
        start.x-=b.ox; start.y-=b.oy; start.w=-b.angle-b.yaw_offset;
        assert(!traj_action(&t,&go,start,100,0));
        float peak=0.f;
        for(unsigned i=0;i<=1000;i++) {
            t.elapsed=t.law.total*i*.001f;
            assert(traj_tick(&t,(vec3){0},(vec3){0},0,100));
            float v,x=scurve_eval(&t.law,t.elapsed,&v);
            assert(fabsf(t.ref.pos.w-sign*x)<.00001f && fabsf(t.ref.vel.w-sign*v)<.00001f);
            peak=fmaxf(peak,fabsf(t.ref.vel.w));
        }
        assert(fabsf(peak-b.max_w)<.00001f);
        traj_halt(&t,0);
    }
    puts("V6.1 PURE_TURN reference +/-90deg actual peak +/-60deg/s 2002 samples PASS");
    puts("V6.1 NUDGE modes=0,1,2 map byte-identical PURE_TURN peak=60deg/s");
}
static void endpoint_test(void)
{
    /* Jitter can exceed the strict speed gate, but alone cannot release
     * a trajectory without a second slow-speed sensor and bounded drift. */
    for(int k=0;k<6;k++) {
        trajectory_t t={0};
        traj_ctrl_t c={.action=4,.timeout_ms=3000,.token=1,.dx=100,.vmax=100};
        assert(!traj_action(&t,&c,(vec3){0},0,0));
        t.elapsed=t.law.total;
        t.slow_wheels=k!=1;
        for(int j=0;j<8;j++) {
            float u=(j&1)?-1.f:1.f;
            vec3 q={.010f+(k==2?.0021f:.001f*u),.001f*u,k==3?.002f:0};
            vec3 v={k==4?.017f:k==5?.012f:.012f*u,0,0};
            int active=traj_tick(&t,q,v,.02f,20*(j+1));
            if(!k && j==5) {assert(!active && t.state==T_DONE);break;}
            assert(active && t.state==T_RUNNING);
        }
    }
    puts("PASS endpoint jitter: 6 fresh corroborated samples, speed/angle/drift rejection");
}

#include "se2_test.h"
int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    lqr_test(); qp_test(); cbf_test(); limits_test(); spline_test(); endpoint_test();
    patch_limits();
    rolling62(); envelope62(); dock62(); polled62();
    return 0;
}
