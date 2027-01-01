/* Offline plant adapted from RK3588-V3/tests/closed_loop.c (original digest in
 * provenance.json). Offset 0 is a continuous circuit with residual coast.
 * 1..8 are independent perturbations on the inset grid. 9..16 keep the
 * original cleared start and run continuously. 17 and 18 translate the
 * start by 1 mm. 19 and 20 add continuous opposed 1 mm OPS errors. */
#include "chassis/drive.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
void r1_sdf(const double*,int,double,double,double,double,double*);
typedef struct {
    vec3 q,v;
    float cmd[20][4], wheel[4],eff,drift,edge;
    int jitter;
#ifdef RACE_TEST
    int16_t stagger[4];
#endif
    unsigned ms,lag;
    const double *obs;
    int count,slip;
    double gap;
} floor_t;
typedef struct {
    double seconds,clearance,xy,yaw,cbf,relaxed,ticks,state,error,bad,progress,slip,estimated,false_stops;
#ifdef RACE_TEST
    double done_xy,done_yaw,knots,min_join,min_interior;
#endif
} report_t;

static double distance_at(floor_t *p) {
    double x[5];
    r1_sdf(p->obs,p->count,2400,p->q.x*1000.,p->q.y*1000.,p->q.w,x);
    return x[0];
}

static void step(floor_t *p, const int16_t sent[4]){
    float *dst=p->cmd[p->ms/5%20];
    unsigned slot=(p->ms/5+20-p->lag/5)%20;
    const float *delayed=p->cmd[slot], *old=p->cmd[(slot+19)%20];
    float z[4];
    for(int j=0;j<4;j++){
        dst[j]=(j==1?-1.f:1.f)*sent[j]*CHASSIS_WHEEL_MPS_PER_X10;
        /* Preserve the original RK update at 5 ms multiples. For an edge
         * inside this interval, integrate the two constant inputs in order. */
        if(p->lag%5)
            p->wheel[j]=.71653131f*p->wheel[j]+(p->edge-.71653131f)*old[j]+(1.f-p->edge)*delayed[j];
        else p->wheel[j]+=.28346869f*(delayed[j]-p->wheel[j]);
        z[j]=p->eff*p->wheel[j];
    }
    if(p->slip && p->ms%790>=370 && p->ms%790<510) z[3]*=.68f;
    float x=.25f*(z[0]+z[1]+z[2]+z[3]);
    float y=.25f*(-z[0]+z[1]-z[2]+z[3])/1.45f;
    float w=.25f*(-z[0]+z[1]+z[2]-z[3])/.2246f;
    /* A wheel imbalance couples translation to yaw; it vanishes at rest. */
    p->v=(vec3){x,y,w+p->drift*fminf(1.f,norm(x,y)/.2f)};
    vec3 m=rotate(mul(p->v,.005f),p->q.w+.0025f*p->v.w);
    double before=distance_at(p);
    p->q=add(p->q,m); p->q.w=wrap(p->q.w); p->ms+=5;
    double bound=500.*(norm(m.x,m.y)+.201557f*fabsf(m.w));
    p->gap=fmin(p->gap,fmin(before,distance_at(p))-bound);
}

static ops_sample_t measure(const floor_t *p,const traj_begin_t *b){
    vec3 r=rotate((vec3){p->q.x-b->tx,p->q.y-b->ty,0},-b->angle);
    float noise=p->jitter ? .001f*p->jitter*sinf(.071f*p->ms):.000075f*sinf(.21f*p->ms);
    float transverse=p->jitter ? .001f*p->jitter*cosf(.030f*p->ms):-noise;
    float yaw=wrap(p->q.w-b->angle-b->yaw_offset)/b->yaw_sign;
    ops_sample_t a={.rx_ms=p->ms,.seq=p->ms/10,.sx=1,.sy=1};
    /* This fixture bypasses ops_receive. Mirror the accepted BEGIN only
     * in the private sample metadata, never in the raw POSE yaw. */
    if(b->x_sign==1 && b->y_sign==1 && b->yaw_sign==1 && fabsf(b->yaw_offset)<=8.f*RAD)
        a.yaw_offset_rad=b->yaw_offset;
    a.pose=(ops_pose_t){p->ms,2,0x39,(int32_t)lroundf(((r.x-b->ox)/b->x_sign+noise)*1.e5f),
        (int32_t)lroundf(((r.y-b->oy)/b->y_sign+transverse)*1.e5f),
        (int32_t)lroundf(yaw*(1000.f/RAD)),short_sat(p->v.w*100.f/RAD),15,-20,3};
    return a;
}

static void feedback(drive_t *d,floor_t *p,const int16_t sent[4],const traj_begin_t *b){
    for(int i=0;i<2;i++) step(p,sent);
    int16_t rpm[4];
    for(int i=0;i<4;i++){
        float rim=p->wheel[i];
        if(p->slip && i==3 && p->ms%790>=370 && p->ms%790<510) rim*=1.22f;
        rpm[i]=short_sat((i==1 || i==2?-rim:rim)/CHASSIS_WHEEL_MPS_PER_X10);
    }
    ops_sample_t c=measure(p,b);
#ifdef RACE_TEST
    unsigned i=(p->ms/10-1)%4;
    p->stagger[i]=rpm[i];
    drive_inputs(d,sent,p->stagger,p->ms>=40U?32U:65535U);
#else
    drive_inputs(d,sent,rpm,3);
#endif
    drive_sample(d,&c);drive_fuse(d,p->ms);
}

static _Thread_local drive_t d;
static _Thread_local unsigned received,invalid;
static void ingest(unsigned port,uint8_t kind,uint16_t seq,const uint8_t *p,uint16_t n,uint32_t now,uint8_t good){
    (void)seq;(void)now;
    if(!good || kind!=TRAJ_UPLOAD) {invalid=100;return;}
    uint8_t rc=traj_upload(&d.path,p,n,port);
    ++received;
    if(rc) invalid=1000*received+rc;
}

int replay(const uint8_t *stream,const int *sizes,int n,const double *obs,int count,
           int lag,double eff,double drift,int slip,int offset,report_t *results,double *trace,int cap){
    if(n<1 || n>8 || lag<5 || lag>90 || !obs) return -1;

    drive_reset(&d);

    floor_t plant={.lag=(unsigned)lag,.eff=(float)eff,.drift=(float)drift,
                   .obs=obs,.count=count,.slip=slip,.edge=expf(-(5-lag%5)/15.f),
                   .jitter=offset==19?1:offset==20?-1:0};
    int index=0;
    for(int leg=0;leg<n;leg++){
        if(offset>0 && offset<=8) drive_reset(&d);
        report_t *o=results+leg;
        trajectory_t *t=&d.path;
        parser_t parser={0};
        received=invalid=0;
        for(int j=0;j<sizes[leg];j++)
            r1_feed(&parser,0,*stream++,plant.ms,ingest);
        if(invalid || received!=t->head.count+2U || t->state!=T_READY) {
            o->bad=invalid; o->progress=t->index; return 1+leg;
        }
        if(!leg || (offset>0 && offset<=8)){
            plant.q=(vec3){t->seg[0].ax,t->seg[0].ay,t->seg[0].a_yaw};
            if(offset && offset<19){
                int m=(offset-1)%8;
                if(offset<=8){
                    /* Full +/-8 mm box would start inside the boundary wall at dock. */
                    if(!leg){ plant.q.x+=plant.q.x>1.2f?-.010f:.010f; plant.q.y+=.015f; }
                    plant.ms=0;
                    plant.v=(vec3){0};
                    memset(plant.wheel,0,sizeof plant.wheel);
                    memset(plant.cmd,0,sizeof plant.cmd);
                }
                float sign=offset==17?1.f:-1.f;
                plant.q.x+=offset<17?(m&1?.008f:-.008f):sign*.001f;
                plant.q.y+=offset<17?(m&2?.008f:-.008f):sign*.001f;
                if(offset<17) plant.q.w+=(m&4?2:-2)*RAD;
            }
            ops_sample_t a=measure(&plant,&t->head);
            int16_t zero[4]={0};
            drive_inputs(&d,zero,zero,0);
            if(!drive_sample(&d,&a))return 11;
        }
        plant.gap=distance_at(&plant);
        o->estimated=1.e9;
        unsigned start=plant.ms;
        traj_ctrl_t action={.action=1,.token=t->head.token};
        if(traj_action(t,&action,drive_pose(&d),plant.ms,0))return 20+leg;
        action.action=2;
#ifdef RACE_TEST
        unsigned previous=0;
        o->min_join=o->min_interior=1.e6;
#endif
        while(t->state==T_RUNNING && plant.ms-start<40000U) {
            if((plant.ms-start)%80==0 && traj_action(t,&action,drive_pose(&d),plant.ms,0))return 30+leg;
            /* Observe the same instant as the upper computer. Round to the
             * 0x81 quantities before applying BEGIN and querying map clearance.
             * Estimated intrusion is tested separately from actual contact. */
            vec3 sensed=drive_pose(&d);
#ifndef RK_FLOAT_REFERENCE
            sensed.x=lroundf(sensed.x*1.e5f)*1.e-5f;
            sensed.y=lroundf(sensed.y*1.e5f)*1.e-5f;
            sensed.w=lroundf(sensed.w*(1000.f/RAD))*(RAD*.001f);
#endif
            vec3 mapped=traj_map(&t->head,sensed);
            double est[5];
            r1_sdf(obs,count,2400,mapped.x*1000.,mapped.y*1000.,mapped.w,est);
            o->estimated=fmin(o->estimated,est[0]);
            if(est[0]<=0 && distance_at(&plant)>0) o->false_stops++;
            drive_step(&d,(vec3){0},1,plant.ms,.010f);
#ifdef RACE_TEST
            if(t->index>0 && t->index+1<t->head.count)
                o->min_interior=fmin(o->min_interior,1000*norm(plant.v.x,plant.v.y));
            if(previous!=t->index) {
                if(t->index!=previous+1) return 70+leg;
                ++o->knots;
                o->min_join=fmin(o->min_join,1000*norm(plant.v.x,plant.v.y));
                previous=t->index;
            }
            if(t->state==T_DONE) {
                const traj_seg_t *end=t->seg+t->head.count-1;
                o->done_xy=1000*norm(plant.q.x-end->bx,plant.q.y-end->by);
                o->done_yaw=fabsf(wrap(plant.q.w-end->b_yaw))/RAD;
            }
#else
            /* Check the physical state at DONE, not just 220 ms later. */
            if(t->state==T_DONE) {
                const traj_seg_t *end=t->seg+t->head.count-1;
                float xy=1000*norm(plant.q.x-end->bx,plant.q.y-end->by);
                float yaw=fabsf(wrap(plant.q.w-end->b_yaw))/RAD;
                if(!(xy<1.25f && yaw<.10f)) {
                    fprintf(stderr,"DONE leg=%d lag=%d %.6f mm %.6f deg\n",leg,lag,xy,yaw);
                    return 80+leg;
                }
            }
#endif
            if(trace && index<cap) {
                double *r=trace+index++*11;
                r[0]=leg;r[1]=plant.ms;r[2]=t->index;r[3]=plant.q.x*1000;
                r[4]=plant.q.y*1000;r[5]=plant.q.w;r[6]=t->cte*1000;
                r[7]=t->min_h*1000;r[8]=d.output.cbf;r[9]=t->elapsed;r[10]=distance_at(&plant);
            }
            o->ticks++;o->cbf+=d.output.cbf;o->relaxed+=(d.output.limited&2)!=0;
            o->slip+=d.ekf.slip;
            int16_t sent[4];
            memcpy(sent,d.output.rpm,sizeof sent);
            for(int k=0;k<4;k++) if(abs(sent[k])>2800)return 40+leg;
            feedback(&d,&plant,sent,&t->head);
        }
        o->seconds=.001*(plant.ms-start);
        for(int j=0;j<22;j++) feedback(&d,&plant,(int16_t[4]){0},&t->head);
        const traj_seg_t *last=t->seg+t->head.count-1;
        o->clearance=plant.gap;
        o->xy=1000*norm(plant.q.x-last->bx,plant.q.y-last->by);
        o->yaw=fabsf(wrap(plant.q.w-last->b_yaw))/RAD;
        o->state=t->state;o->error=t->err;o->bad=d.ekf.hard;o->progress=t->index;
#ifdef RACE_TEST
        if(t->state!=T_DONE || plant.gap<=0 || o->estimated<=0 || o->false_stops) return 50+leg;
#else
        if (t->state!=T_DONE || plant.gap<=0 || o->estimated<=0 || o->false_stops || !(o->xy<1.25 && o->yaw<.10)) return 50+leg;
#endif
    }
    return 0;
}
