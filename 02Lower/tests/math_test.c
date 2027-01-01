/* Deterministic dynamics, estimator invariants and independent optimality tests. */
#include "chassis/drive.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void near_(float x,float ref,float tol,int line)
{
    if(!(fabsf(x-ref)<=tol)) {
        fprintf(stderr,"line %d: %.9g vs %.9g tolerance %.9g\n",line,x,ref,tol);
        abort();
    }
}
#define NEAR(x,ref,tol) near_((x),(ref),(tol),__LINE__)
static uint32_t seed=0xa45318b1;
static float uniform(void)
{
    seed=1664525U*seed+1013904223U;
    return ((int32_t)(seed>>8)-8388608)*(1.f/8388608);
}
static ops_sample_t measure(uint32_t tick,vec3 q,float w)
{
    ops_pose_t p={tick,1,0x39,(int32_t)lroundf(q.x*1.e5f),(int32_t)lroundf(q.y*1.e5f),
        (int32_t)lroundf(q.w*1000/RAD),short_sat(w*100/RAD),15,-20,2};
    return (ops_sample_t){p,tick,(uint16_t)(tick/10),0,1,1,0};
}
static void check_covariance(const pose_ekf_t *e)
{
    double l[6][6]={0};
    for(int i=0;i<6;i++) for(int j=0;j<=i;j++) {
        double x=e->P[i][j];
        assert(x==e->P[j][i]);
        for(int k=0;k<j;k++) x-=l[i][k]*l[j][k];
        if(i==j) { assert(x>0. && isfinite(x)); l[i][j]=sqrt(x); }
        else l[i][j]=x/l[j][j];
    }
}
static void estimation(void)
{
    for(int i=1;i<=120;i++) {
        pose_ekf_t e={.gyro=1};
        float t=.001f*i,psi=3*uniform(),rate=4*uniform(),a=rate*t,theta=psi+a;
        e.x[2]=psi;
        pose_predict(&e,t,rate,(vec3){0},0);
        float q=2.25f*t;
        NEAR(e.P[0][0],q*t*t/3,1.e-9f); NEAR(e.P[1][1],q*t*t/3,1.e-9f);
        NEAR(e.P[3][3],q,1.e-8f); NEAR(e.P[4][4],q,1.e-8f);
        NEAR(e.P[0][3],.5f*q*t*cosf(theta),5.e-9f);
        NEAR(e.P[1][3],.5f*q*t*sinf(theta),5.e-9f);
        NEAR(e.P[0][4],-e.P[1][3],1.e-10f); NEAR(e.P[1][4],e.P[0][3],1.e-10f);
        check_covariance(&e);
        e.x[3]=.6f; e.x[4]=.8f;
        pose_predict(&e,t,rate,(vec3){0},0);
        NEAR(e.x[3],.6f*cosf(a)+.8f*sinf(a),2.e-7f);
        NEAR(norm(e.x[3],e.x[4]),1,2.e-7f);
        e.x[3]=e.x[4]=0;
        pose_predict(&e,t,0,(vec3){1,-.3f,0},1);
        NEAR(e.x[3],1-expf(-t/.14f),1.e-7f);
        NEAR(e.x[4],-.3f*e.x[3],1.e-7f);
    }
    pose_ekf_t e={0};
    ops_sample_t a=measure(0xfffffff0,(vec3){0},0);
    assert(pose_sample(&e,&a,(vec3){0},0,0));
    a=measure(4,(vec3){0},0);
    assert(pose_sample(&e,&a,(vec3){0},0,0) && !e.reset);
    assert(!pose_sample(&e,&a,(vec3){0},0,0));
    for(int i=1;i<=80;i++) {
        a=measure(4+10*i,(vec3){0},0);
        assert(pose_sample(&e,&a,(vec3){0},0,0)); check_covariance(&e);
    }
    pose_ekf_t saved=e;
    a=measure(814,(vec3){.079f,0,0},0);
    assert(!pose_sample(&e,&a,(vec3){0},0,0) && e.hard==1 && e.stamp==804);
    assert(e.x[3]==0 && e.x[4]==0);
    ++saved.hard;
    assert(!memcmp(&e,&saved,sizeof(e)));
    for(unsigned j=0;j<2;j++) {
        a=measure(964+10*j,(vec3){.025f,.001f,.01f},1.f);
        a.yaw_offset_rad=.07f;
        assert(!pose_sample(&e,&a,(vec3){1,-1,.3f},1,0));
        ++saved.hard;
        assert(!memcmp(&e,&saved,sizeof(e)));
    }
    assert(e.tick==804 && !e.x[3] && !e.x[4]);
    printf("V6.1 rollback dt=160/170ms jump=25mm tick=%u hard=%u velocity=0 x/P/metadata unchanged\n",e.tick,e.hard);
    e=saved;
    a=measure(984,(vec3){.005f,0,0},0);
    assert(pose_sample(&e,&a,(vec3){0},0,0) && e.reset && e.tick==984 && !e.x[3]);
    int soft=0;
    float jump=0;
    for(int i=1;i<400;i++) {
        e=saved;
        a=measure(814,(vec3){i*.00005f,0,0},0);
        if(pose_sample(&e,&a,(vec3){0},0,0) && e.soft) {
            jump=fmaxf(jump,fabsf(e.x[3]));
            check_covariance(&e);
            soft++;
        }
    }
    printf("soft_max_mps=%.7f\n",jump);
    assert(soft>0 && jump<.65f);
    e=saved; e.x[5]=.0061f; e.P[5][5]=2.2e-7f;
    float bw=e.x[5],bb=e.P[5][5];
    a=measure(830,(vec3){.61f,.88f,.91f},.1f); a.pose.epoch_id=2;
    assert(pose_sample(&e,&a,(vec3){1,1,0},1,0) && e.reset);
    assert(e.x[3]==0 && e.x[4]==0 && e.x[5]==bw && e.P[5][5]==bb);
    for(int i=0;i<6;i++) for(int j=0;j<6;j++) if(i!=j) assert(e.P[i][j]==0);
    NEAR(e.x[0],.61f,1.e-6f); NEAR(e.x[1],.88f,1.e-6f);
    wheel_rls_t r;
    rls_reset(&r); r.ky=.95f;
    float v[]={-.58f,.58f,-.58f,.58f};
    NEAR(wheel_body(v,&r,0).y,.38f,1.e-7f);
    e.reset=0; e.x[3]=.02f; e.x[4]=.365f;
    e.P[0][4]=e.P[4][0]=1.e-5f; e.P[5][3]=e.P[3][5]=1.e-6f;
    saved=e; pose_ekf_wheel_update(&e,v,&r);
    assert(e.fused && !e.slip && e.x[4]>.365f && e.x[4]<.38f);
    int fixed[]={0,1,2,5};
    for(int i=0;i<4;i++) {
        int j=fixed[i];
        assert(e.x[j]==saved.x[j]);
        for(int k=0;k<4;k++) assert(e.P[j][fixed[k]]==saved.P[j][fixed[k]]);
    }
    check_covariance(&e);
    e=saved; e.x[4]=0; pose_ekf_wheel_update(&e,v,&r);
    assert(e.slip && e.x[4]==0);
    e=saved; v[3]+=.10f; pose_ekf_wheel_update(&e,v,&r);
    assert(!e.fused && e.slip);
    printf("PASS CWNA/rotation=120 soft=%d hard=1 epoch_bias_exact=1 Schmidt=1 IGG=1\n",soft);
}
static void identify(void)
{
    float worst=0,max_cross=0,restored=0;
    unsigned skips=0,updates=0;
    for(unsigned pct=90;pct<=105;pct++) for(int skid=0;skid<=1;skid++) {
        drive_t d; drive_reset(&d);
        const float eff=.01f*pct,cross=(pct&1)?.042f:-.042f;
        vec3 q={0};
        ops_sample_t init=measure(0,q,0);
        assert(drive_sample(&d,&init));
        for(unsigned i=1;i<=1800;i++) {
            vec3 nominal={.34f*sinf(.013f*i),.21f*sinf(.016f*i),.64f*cosf(.019f*i)};
            float rim[4],ground[4];
            int16_t sent[4],feedback[4];
            float x=nominal.x,y=nominal.y*1.45f,w=nominal.w*.2246f;
            float ideal[]={x-y-w,x+y+w,x-y+w,x+y-w};
            int slip=skid && i%79>=37 && i%79<51 && fabsf(ideal[3])>.29f;
            for(int j=0;j<4;j++) {
                int raw=(int)lroundf(ideal[j]/CHASSIS_WHEEL_MPS_PER_X10);
                sent[j]=(int16_t)(raw*(j==1?-1:1));
                feedback[j]=(int16_t)lroundf((j==1 || j==2?-raw:raw)*((slip && j==3)?1.22f:1));
                rim[j]=raw*CHASSIS_WHEEL_MPS_PER_X10;
                ground[j]=eff*rim[j]*((slip && j==3)?.68f:1);
            }
            vec3 real={(ground[0]+ground[1]+ground[2]+ground[3])*.25f,
                (-ground[0]+ground[1]-ground[2]+ground[3])/(4*1.45f),
                (-ground[0]+ground[1]+ground[2]-ground[3])/(4*.2246f)+cross*nominal.x};
            wheel_rls_t old=d.rls;
            drive_inputs(&d,sent,feedback,2);
            d.active=1;
            for(unsigned k=0;k<2;k++) {
                q=add(q,rotate(mul(real,.01f),q.w+real.w*.005f)); q.w=wrap(q.w);
                ops_sample_t a=measure(i*20-10+k*10,q,real.w);
                assert(drive_sample(&d,&a));
            }
            drive_fuse(&d,i*20);
            check_covariance(&d.ekf);
            if(slip) {
                assert(d.residual>.025f && !memcmp(&old,&d.rls,sizeof old));
                ++skips;
            }
            assert(d.rls.kx>=.85f && d.rls.kx<=1.15f && d.rls.ky>=.85f && d.rls.ky<=1.15f);
            assert(d.rls.kw>=.85f && d.rls.kw<=1.15f && d.rls.cwx>=.85f && d.rls.cwx<=1.15f);
            vec3 rows[4]; wheel_rows(&d.rls,rows);
            vec3 body=wheel_body(rim,&d.rls,0);
            for(int j=0;j<4;j++) restored=fmaxf(restored,fabsf(dot(rows[j],body)-rim[j]));
        }
        float err=fmaxf(fabsf(d.rls.kx-eff),fmaxf(fabsf(d.rls.ky-eff),fabsf(d.rls.kw-eff)));
        float yaw=fabsf(d.rls.cwx-1-cross);
        printf("RLS %u%% skid=%d kx=%.7f ky=%.7f kw=%.7f cwx=%.7f n=%u\n",
               pct,skid,d.rls.kx,d.rls.ky,d.rls.kw,d.rls.cwx,d.rls.updates);
        worst=fmaxf(worst,err); max_cross=fmaxf(max_cross,yaw); updates+=d.rls.updates;
        wheel_rls_t lock=d.rls;
        rls_update(&d.rls,(vec3){1,1,1},(vec3){0},0,0);
        rls_update(&d.rls,(vec3){1,1,1},(vec3){0},.025f,1);
        assert(!memcmp(&lock,&d.rls,sizeof lock));
    }
    printf("RLS runs=32 updates=%u frozen=%u gain_error=%.8g coupling_error=%.8g inverse_mps=%.8g\n",
           updates,skips,worst,max_cross,restored);
    assert(skips && worst<.003f && max_cross<.003f && restored<.00021f);
}
/* Dense double-precision F P F' + Q with arbitrary correlated inputs.
 * This reference deliberately does not use the MCU triangular product. */
static void full_covariance(void)
{
    double peak=0;
    for(unsigned test=0; test<2000; test++) {
        pose_ekf_t e={.gyro=test&1};
        unsigned active=(test>>1)&1U;
        double F[6][6]={{0}},Q[6][6]={{0}},P[6][6],L[6][6];
        for(int j=0;j<6;j++) {
            e.x[j]=uniform();
            F[j][j]=1;
            for(int k=0;k<6;k++) L[j][k]=uniform()*.04;
        }
        for(int j=0;j<6;j++) for(int k=0;k<6;k++) {
            double v=(k==j?.001:0);
            for(int t=0;t<6;t++) v+=L[j][t]*L[k][t];
            P[j][k]=e.P[j][k]=(float)v;
        }
        float dt=.001f*(test%120+1),rate=5.f*uniform();
        vec3 u={uniform(),uniform(),0};
        double a=active?1-exp(-dt/.14):0,p=e.x[2],s=sin(p),c=cos(p);
        double h=rate*(double)dt,cr=cos(h),sr=sin(h),b=e.gyro?-dt:0;
        double vx=e.x[3]*(1-a)+a*u.x,vy=e.x[4]*(1-a)+a*u.y;
        double xx=(e.x[3]+vx)*.5*dt,yy=(e.x[4]+vy)*.5*dt,t=(1-a*.5)*dt;
        F[0][2]=-s*xx-c*yy; F[1][2]=c*xx-s*yy;
        F[0][3]=F[1][4]=c*t; F[1][3]=s*t; F[0][4]=-s*t;
        F[2][5]=b;
        F[3][3]=F[4][4]=(1-a)*cr; F[3][4]=(1-a)*sr; F[4][3]=-(1-a)*sr;
        F[3][5]=b*(cr*vy-sr*vx); F[4][5]=-b*(cr*vx+sr*vy);
        double g=2.25*dt,f=.5*g*dt;
        Q[0][0]=Q[1][1]=g*dt*dt/3; Q[3][3]=Q[4][4]=g;
        Q[2][2]=(e.gyro?3.6e-5:.03)*dt;
        Q[5][5]=1.225e-7*dt;
        Q[0][3]=Q[3][0]=Q[1][4]=Q[4][1]=f*cos(p+h);
        Q[0][4]=Q[4][0]=-f*sin(p+h); Q[1][3]=Q[3][1]=f*sin(p+h);
        pose_predict(&e,dt,rate,u,(uint8_t)active);
        check_covariance(&e);
        for(int j=0;j<6;j++) for(int k=0;k<6;k++) {
            double expected=Q[j][k];
            for(int m=0;m<6;m++) for(int n=0;n<6;n++)
                expected+=F[j][m]*P[m][n]*F[k][n];
            peak=fmax(peak,fabs(e.P[j][k]-expected));
        }
    }
    printf("PASS dense covariance 2000 x 36 cells max_err=%.10g\n",peak);
    assert(peak<6.e-8);
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    estimation(); full_covariance(); identify();
    return 0;
}
