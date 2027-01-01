/* Independent plant, geometry and needle tests. The estimator, trajectory
 * execution, controller, allocation and protocol are the firmware sources. */
#include "chassis/drive.h"
#include "field_data.h"
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
#include <string.h>
#include <time.h>

static float gap(vec3 q)
{
    /* Signed separating-axis lower bound, OBB against every map rectangle. */
    float c=cosf(q.w),s=sinf(q.w),ac=fabsf(c),as=fabsf(s);
    float ex=.145f*ac+.140f*as,ey=.145f*as+.140f*ac;
    float best=.5f;
    for(size_t i=0;i<sizeof(boxes)/sizeof(boxes[0]);i++) {
        const float *b=boxes[i];
        float x=q.x-b[0],y=q.y-b[1];
        float dx=fabsf(x)-b[2]-ex;
        if(dx>=best) continue;
        float dy=fabsf(y)-b[3]-ey;
        if(dy>=best) continue;
        float u=fabsf(c*x+s*y)-.145f-ac*b[2]-as*b[3];
        float v=fabsf(c*y-s*x)-.140f-as*b[2]-ac*b[3];
        best=fminf(best,fmaxf(fmaxf(dx,dy),fmaxf(u,v)));
    }
    return best;
}

typedef struct {
    vec3 q,v;
    float rpm[4],command[20][4];
    float gain,minimum,prev_gap,decay;
    unsigned delay,slip,ms;
    int jitter;
} plant_t;

static void plant(plant_t *p)
{
    unsigned slot=((p->ms+100)/5-p->delay/5)%20;
    const float *cmd=p->command[slot], *old=p->command[(slot+19)%20];
    float z[4];
    for(int i=0;i<4;i++) {
        /* Split the interval at the exact command edge (even for 21..24
         * ms delays). Analytic integral of 15 ms motor lag. */
        float duration=p->delay%5;
        float start=p->rpm[i];
        float end=.7165313106f*start+(p->decay-.7165313106f)*old[i]+(1-p->decay)*cmd[i];
        float mean=cmd[i]+(old[i]-cmd[i])*(duration*.2f)+3.f*(start-end);
        p->rpm[i]=end;
        z[i]=mean*p->gain;
    }
    /* Periodic unloaded RL. The encoder is *not* told about ground loss. */
    if(p->slip && p->ms%790>=370 && p->ms%790<510) z[3]*=.68f;
    p->v=(vec3){(z[0]+z[1]+z[2]+z[3])*.25f,
        (-z[0]+z[1]-z[2]+z[3])/(4*1.45f),(-z[0]+z[1]+z[2]-z[3])/(4*.2246f)};
    vec3 motion=rotate(mul(p->v,.005f),p->q.w+.0025f*p->v.w);
    p->q=add(p->q,motion);
    p->q.w=wrap(p->q.w);
    p->ms+=5;
    /* Every intermediate body point is within this distance of an endpoint. */
    float bound=.5f*(norm(motion.x,motion.y)+.20156f*fabsf(motion.w));
    float current=gap(p->q);
    p->minimum=fminf(p->minimum,fminf(current,p->prev_gap)-bound);
    p->prev_gap=current;
}

static ops_sample_t observe(const plant_t *p)
{
    ops_sample_t s={.rx_ms=p->ms,.seq=p->ms/10,.sx=1,.sy=1};
    float noise=p->jitter ? .001f*p->jitter*sinf(.071f*p->ms):.000075f*sinf(.21f*p->ms);
    float transverse=p->jitter ? .001f*p->jitter*cosf(.030f*p->ms):-noise;
    s.pose=(ops_pose_t){p->ms,2,0x39,(int32_t)lroundf((p->q.x+noise)*1.e5f),
        (int32_t)lroundf((p->q.y+transverse)*1.e5f),(int32_t)lroundf(p->q.w*(1000.f/RAD)),
        short_sat(p->v.w*100.f/RAD),15,-20,3};
    return s;
}
static void load(drive_t *d,const traj_seg_t *seg,int n,vec3 q)
{
    trajectory_t *t=&d->path;
    traj_begin_t b={.count=n,.token=seg->token,.timeout_ms=35000,.x_sign=1,.y_sign=1,.yaw_sign=1,.max_v=1,.max_w=3.2f};
    assert(!traj_upload(t,(const uint8_t*)&b,sizeof b,0));
    uint16_t crc=r1_crc(65535,&b,sizeof b);
    for(int i=0;i<n;i++) {
        int rc=traj_upload(t,(const uint8_t*)&seg[i],sizeof(*seg),0);
        if(rc) fprintf(stderr,"segment %u[%d] rejected %d\n",b.token,i,rc);
        assert(!rc);
        crc=r1_crc(crc,seg+i,sizeof(*seg));
    }
    traj_commit_t end={2,0,crc,b.token};
    assert(!traj_upload(t,(const uint8_t*)&end,sizeof end,0));
    traj_ctrl_t start={.action=1,.token=b.token};
    assert(!traj_action(t,&start,q,0,0));
}

static FILE *csv,*trace;
static unsigned total,failed,collisions,stops,ticks,cbf,slipping,relaxed;
static float max_xy,max_yaw,min_gap=100;
static void run(int z,int leg,int delay,int eff,int slip,int mask,int verbose)
{
    const traj_seg_t *seg=legs[z-1][leg-1];
    int n=0;
    while(n<8 && seg[n].sub) ++n;
    const traj_seg_t *last=seg+n-1;
    drive_t d;
    drive_reset(&d);
    plant_t p={.q={seg[0].ax,seg[0].ay,seg[0].a_yaw},.delay=delay,.gain=.01f*eff,.slip=slip};
    /* 0..7 full physical grid, 8 exact, 9..16 original start (only the
     * physically clear corners), 17/18 opposite phases of 1 mm OPS jitter. */
    if(mask<8 || (mask>=9 && mask<=16)) {
        int i=mask<8?mask:mask-9;
        p.q.x+=.008f*(i&1?1:-1);
        p.q.y+=.008f*(i&2?1:-1);
        p.q.w+=2*RAD*(i&4?1:-1);
        if(leg==1 && mask<8) { p.q.x+=(z==1?-.010f:.010f); p.q.y+=.015f; }
    }
    if(mask>=17) p.jitter=(mask==17 ? 1:-1);
    p.decay=expf(-(5.f-delay%5)/15.f);
    p.minimum=p.prev_gap=gap(p.q);
    assert(p.minimum>0);
    ops_sample_t a=observe(&p);
    int16_t sent[4]={0},rpm[4]={0};
    drive_inputs(&d,sent,rpm,0);
    assert(drive_sample(&d,&a));
    load(&d,seg,n,p.q);
    unsigned active=0,skid=0,extra=0;
    while(d.path.state==T_RUNNING) {
        traj_ctrl_t pulse={.action=2,.token=seg->token};
        if(p.ms%80==0) assert(!traj_action(&d.path,&pulse,p.q,p.ms,0));
        drive_step(&d,(vec3){0},1,p.ms,.010f);
        if(d.path.state==T_DONE) {
            assert(1000*norm(p.q.x-last->bx,p.q.y-last->by)<1.25f);
            assert(fabsf(wrap(p.q.w-last->b_yaw))/RAD<.10f);
        }
        ++ticks;
        if(d.output.cbf) ++active;
        if(d.output.limited&2) ++extra;
        if(d.ekf.slip) ++skid;
        if(verbose && trace) fprintf(trace,"%d,%d,%u,%u,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%u,%u,%u\n",
             z,leg,p.ms,d.path.index,p.q.x,p.q.y,p.q.w,d.path.ref.pos.x,d.path.ref.pos.y,
             d.path.ref.pos.w,d.path.cte,d.path.min_h,d.output.result.x,d.output.result.y,d.output.result.w,
             d.output.cbf,d.ekf.hard,d.path.state);
        for(int i=0;i<4;i++) {
            sent[i]=d.output.rpm[i];
            assert(abs(sent[i])<=2800);
        }
        for(int j=0;j<2;j++) {
            for(int i=0;i<4;i++)
                p.command[p.ms/5%20][i]=sent[i]*(i==1?-1:1)*(2*PI_F*.0375f/600);
            plant(&p);
        }
        a=observe(&p);
        for(int i=0;i<4;i++) {
            float r=p.rpm[i];
            if(slip && i==3 && p.ms%790>=370 && p.ms%790<510) r*=1.22f;
            rpm[i]=short_sat(r*(i==1 || i==2?-1:1)*600/(2*PI_F*.0375f));
        }
        drive_inputs(&d,sent,rpm,3);
        drive_sample(&d,&a);
        drive_fuse(&d,p.ms);
        assert(p.ms<36000);
    }
    unsigned finish=p.ms;
    while(p.ms-finish<220) {
        memset(p.command[p.ms/5%20],0,sizeof(p.command[0]));
        plant(&p);
    }
    float xy=1000*norm(p.q.x-last->bx,p.q.y-last->by),yaw=fabsf(wrap(p.q.w-last->b_yaw))/RAD;
    int ok=xy<1.25f && yaw<.10f && d.path.state==T_DONE && p.minimum>0;
    ++total;
    cbf+=active; slipping+=skid; relaxed+=extra;
    if(p.minimum<=0) ++collisions;
    if(d.path.state!=T_DONE) ++stops;
    if(!ok && failed++<12)
        fprintf(stderr,"FAIL %d/%d %dms %d%% slip=%d init=%d state=%d err=%d i=%d gap=%.3f dx=%.3f yaw=%.4f hard=%u\n",
                z,leg,delay,eff,slip,mask,d.path.state,d.path.err,d.path.index,p.minimum*1000,xy,yaw,d.ekf.hard);
    max_xy=fmaxf(max_xy,xy); max_yaw=fmaxf(max_yaw,yaw); min_gap=fminf(min_gap,1000*p.minimum);
    if(csv) fprintf(csv,"%d,%d,%d,%d,%d,%d,%u,%u,%u,%.6f,%.6f,%.6f,%u,%u,%u,%u,%d\n",
            z,leg,delay,eff,slip,mask,finish,d.path.state,d.path.err,1000*p.minimum,xy,yaw,active,skid,extra,d.ekf.hard,ok);
}

int main(int argc,char **argv)
{
    int quick=argc<2;
    unsigned initial_overlap=0;
    for(int z=1;z<=2;z++) for(int i=0;i<8;i++) {
        vec3 home={ (z==1?2.25f:.15f)+.008f*(i&1?1:-1),
                    .15f+.008f*(i&2?1:-1), PI_F/2+2*RAD*(i&4?1:-1)};
        float g=gap(home);
        printf("parent start zone=%d mask=%d gap_mm=%.6f %s\n",z,i,1000*g,g<=0?"OVERLAP":"CLEAR");
        initial_overlap+=g<=0;
    }
    assert(initial_overlap==12);
    clock_t start=clock();
    if(!quick) {
        csv=fopen(argv[1],"w"); assert(csv);
        fprintf(csv,"zone,leg,delay_ms,eff_pct,slip,initial_mask,duration_ms,state,error,gap_mm,xy_mm,yaw_deg,cbf_ticks,slip_ticks,slew_relax,ekf_gates,pass\n");
    }
    if(argc>=3) {
        trace=fopen(argv[2],"w"); assert(trace);
        fprintf(trace,"zone,leg,ms,seg,x,y,yaw,ref_x,ref_y,ref_yaw,cte,h,vx,vy,w,cbf,gates,state\n");
    }
    int low=argc>3?atoi(argv[3]):20,high=argc>4?atoi(argv[4]):65;
    assert(low>=20 && low<=high && high<=65);
    for(int z=1;z<=2;z++) for(int leg=1;leg<=8;leg++)
    for(int delay=low;delay<=high;delay+=quick?45:1)
    for(int eff=90;eff<=105;eff+=quick?15:1)
    for(int slip=0;slip<2;slip++) {
        for(int i=0;i<=8;i++)
            run(z,leg,delay,eff,slip,i,delay==65 && eff==90 && slip && i==1);
        if(leg==1) {
            run(z,leg,delay,eff,slip,z==1?11:12,0);
            run(z,leg,delay,eff,slip,z==1?15:16,0);
        }
        run(z,leg,delay,eff,slip,17,0);
        run(z,leg,delay,eff,slip,18,0);
    }
    if(csv) fclose(csv);
    if(trace) fclose(trace);
    double elapsed=(double)(clock()-start)/CLOCKS_PER_SEC;
    printf("runs=%u failed=%u collisions=%u stops=%u gap_mm=%.6f xy_mm=%.6f yaw_deg=%.6f ticks=%u cbf=%u slip=%u slew_relax=%u host_loop_us=%.4f\n",
           total,failed,collisions,stops,min_gap,max_xy,max_yaw,ticks,cbf,slipping,relaxed,elapsed*1.e6/ticks);
    return failed || !slipping || !cbf;
}
