/* Offline rig. The peer directory contains unmodified V6.2 drive, allocation,
 * estimator, spline and UART sources. No feedback is injected into their state.
 * The true pose is continuous through all eight legs, including residual coast. */
#include "chassis/drive.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
void r1_sdf(const double*,int,double,double,double,double,double*);
#include "sweep.h"
static _Thread_local double witnesses[8][5];
void replay_witness(double *out,int n){
    if(n>0 && n<=8)memcpy(out,witnesses,(size_t)n*sizeof *witnesses);
}
typedef struct {
    vec3 q,v;
    float cmd[20][4], wheel[4],eff,drift;
    unsigned ms,lag;
    const double *obs;
    int count,slip;
    double gap,X,Y,W,public_gap;
    double *history;
    unsigned capacity;
} floor_t;

/* Optional output for the next replay on this worker. Copy absolute floor
 * poses after every 5 ms plant step. The controller only sees measure(). */
static _Thread_local double *requested_history;
static _Thread_local unsigned requested_capacity;
void replay_observe(double *history, unsigned capacity) {
    requested_history=history; requested_capacity=history ? capacity : 0;
}
typedef struct {
    double seconds,clearance,xy,yaw,cbf,relaxed,ticks,state,error,bad,progress,slip,estimated,false_stops;
} report_t;

static double distance_at(floor_t *p) {
    double x[5];
    r1_sdf(p->obs,p->count,2400,p->X*1000.,p->Y*1000.,p->W,x);
    return x[0];
}

static void step(floor_t *p, const int16_t sent[4]){
    float *dst=p->cmd[p->ms/5%20];
    const float *delayed=p->cmd[((p->ms+100-p->lag)/5)%20];
    float z[4];
    for(int j=0;j<4;j++){
        dst[j]=(j==1?-1.f:1.f)*sent[j]*CHASSIS_WHEEL_MPS_PER_X10;
        p->wheel[j]+=.28346869f*(delayed[j]-p->wheel[j]);
        z[j]=p->eff*p->wheel[j];
    }
    if(p->slip && p->ms%790>=370 && p->ms%790<510) z[3]*=.68f;
    float vx=.25f*(z[0]+z[1]+z[2]+z[3]);
    float vy=.25f*(-z[0]+z[1]-z[2]+z[3])/1.45f;
    float w=.25f*(-z[0]+z[1]+z[2]-z[3])/.2246f;
    /* A wheel imbalance couples translation to yaw; it vanishes at rest. */
    p->v=(vec3){vx,vy,w+p->drift*fminf(1.f,norm(vx,vy)/.2f)};
    vec3 m=rotate(mul(p->v,.005f),p->q.w+.0025f*p->v.w);
    double before=distance_at(p);
    p->X+=m.x; p->Y+=m.y; p->W+=m.w;
    p->q=(vec3){(float)p->X,(float)p->Y,wrap((float)p->W)}; p->ms+=5;
    if (p->history && p->ms/5<=p->capacity) {
        double *row=p->history+4*(p->ms/5-1);
        row[0]=p->ms; row[1]=p->X*1000.; row[2]=p->Y*1000.; row[3]=p->W;
    }
    audit_sweep(p->obs,p->count,p->X,p->Y,p->W,m.x,m.y,m.w,before,distance_at(p),
                &p->gap,&p->public_gap);
}

static ops_sample_t measure(const floor_t *p,const traj_begin_t *b){
    vec3 r=rotate((vec3){p->q.x-b->tx,p->q.y-b->ty,0},-b->angle);
    float noise=.000075f*sinf(p->ms*.21f);
    float yaw=wrap(p->q.w-b->angle-b->yaw_offset)/b->yaw_sign;
    ops_sample_t a={.rx_ms=p->ms,.seq=p->ms/10,.sx=1,.sy=1};
    a.pose=(ops_pose_t){p->ms,2,0xbb,(int32_t)lroundf(((r.x-b->ox)/b->x_sign+noise)*1.e5f),
        (int32_t)lroundf(((r.y-b->oy)/b->y_sign-noise)*1.e5f),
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
    drive_inputs(d,sent,rpm,3);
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
           int lag,double eff,double drift,int slip,report_t *results,double *trace,int cap){
    if(n<1 || n>8 || lag<5 || lag>90 || lag%5 || !obs) return -1;

    drive_reset(&d);

    floor_t plant={.lag=(unsigned)lag,.eff=(float)eff,.drift=(float)drift,
                   .obs=obs,.count=count,.slip=slip,
                   .history=requested_history,.capacity=requested_capacity};
    replay_observe(NULL,0);
    int index=0;
    for(int leg=0;leg<n;leg++){
        report_t *o=results+leg;
        trajectory_t *t=&d.path;
        parser_t parser={0};
        received=invalid=0;
        for(int j=0;j<sizes[leg];j++)
            r1_feed(&parser,0,*stream++,plant.ms,ingest);
        if(invalid || received!=t->head.count+2U || t->state!=T_READY) {
            o->bad=invalid; o->progress=t->index; return 1+leg;
        }
        if(!leg){
            plant.q=(vec3){t->seg[0].ax,t->seg[0].ay,t->seg[0].a_yaw};
            plant.X=plant.q.x; plant.Y=plant.q.y; plant.W=plant.q.w;
            if(t->seg[0].flags & ZONE_DEPART){
                /* Use the actual berth centre, independent of reference rounding. */
                plant.X=plant.q.x>1.2?2.25:.15; plant.Y=.15; plant.W=1.5707963267948966192;
                plant.q=(vec3){(float)plant.X,(float)plant.Y,(float)plant.W};
            }
            ops_sample_t a=measure(&plant,&t->head);
            int16_t zero[4]={0};
            drive_inputs(&d,zero,zero,0);
            if(!drive_sample(&d,&a))return 11;
        }
        plant.gap=distance_at(&plant);plant.public_gap=2400.;
        double *w=witnesses[leg];w[0]=2400.;w[1]=1000.;w[2]=w[3]=w[4]=0.;
        o->estimated=1.e9;
        unsigned start=plant.ms;
        traj_ctrl_t action={.action=1,.token=t->head.token};
        if(traj_action(t,&action,drive_pose(&d),plant.ms,0))return 20+leg;
        action.action=2;
        while(t->state==T_RUNNING && plant.ms-start<40000U) {
            if((plant.ms-start)%80==0 && traj_action(t,&action,drive_pose(&d),plant.ms,0))return 30+leg;
            /* Same fused map-pose intrusion test as the upper controller.
               Do not use future samples or the true pose for this decision. */
            vec3 mapped=traj_map(&t->head,drive_pose(&d));
            double estimate[5];
            r1_sdf(obs,count,2400,mapped.x*1000.,mapped.y*1000.,mapped.w,estimate);
            o->estimated=fmin(o->estimated,estimate[0]);
            if(estimate[0]<=0. && distance_at(&plant)>0.)o->false_stops++;
            unsigned old=t->index;
            drive_step(&d,(vec3){0},1,plant.ms,.010f);
            if(t->index!=old && t->state==T_RUNNING){
                w[1]=fmin(w[1],hypot(plant.v.x,plant.v.y));w[2]++;
            }
            if(t->index<t->loaded)w[3]=fmax(w[3],t->plan[t->index].stretch);
            w[4]=fmax(w[4],hypot(plant.v.x,plant.v.y));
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
        o->clearance=plant.gap;w[0]=plant.public_gap;
        o->xy=1000*norm(plant.q.x-last->bx,plant.q.y-last->by);
        o->yaw=fabsf(wrap(plant.q.w-last->b_yaw))/RAD;
        o->state=t->state;o->error=t->err;o->bad=d.ekf.hard;o->progress=t->index;
        if (t->state!=T_DONE || plant.gap<=0 || o->xy>3 || o->yaw>.25) return 50+leg;
    }
    return 0;
}

/* Short moves at the storage station. Unlike a long trajectory the NUDGE
 * action builds its own local frame. Keep the physical OPS mounting and
 * field coordinates fixed throughout each three-object placement. */
static _Thread_local floor_t cell;
static _Thread_local traj_begin_t sensor;
static _Thread_local traj_ctrl_t request;

static void cell_rx(unsigned port,uint8_t kind,uint16_t seq,const uint8_t *p,
                    uint16_t n,uint32_t now,uint8_t good) {
    (void)port; (void)seq; (void)now;
    if (good && kind==TRAJ_CTRL && n==sizeof request) {
        memcpy(&request,p,n);
        ++received;
    }
}

int cell_begin(const double *obs,int count,double x,double y,double yaw,
               double mount,int lag,double eff,double drift) {
    if (!obs || count<1 || lag<5 || lag>90 || lag%5) return -1;
    drive_reset(&d);
    cell=(floor_t){.q={(float)x,(float)y,(float)yaw},.X=x,.Y=y,.W=yaw,.obs=obs,.count=count,
                   .lag=(unsigned)lag,.eff=(float)eff,.drift=(float)drift};
    sensor=(traj_begin_t){.tx=(float)x,.ty=(float)y,.angle=(float)(yaw+mount),
                         .yaw_offset=(float)-mount,.x_sign=1,.y_sign=1,.yaw_sign=1};
    cell.gap=distance_at(&cell);
    ops_sample_t a=measure(&cell,&sensor);
    int16_t zero[4]={0};
    drive_inputs(&d,zero,zero,0);
    if(!drive_sample(&d,&a) || cell.gap<4.)return 1;
    return 0;
}

int cell_step(const uint8_t *data,int len,double *out) {
    if(!data || len!=30 || !out)return -1;
    parser_t parser={0};
    received=0;
    for(int j=0;j<len;j++) r1_feed(&parser,0,data[j],cell.ms,cell_rx);
    if(received!=1 || request.action!=4 || request.mode!=0)return 2;
    trajectory_t *t=&d.path;
    uint32_t start=cell.ms;
    if(traj_action(t,&request,drive_pose(&d),cell.ms,0))return 3;
    traj_ctrl_t pulse={.action=2,.token=request.token};
    while(t->state==T_RUNNING && cell.ms-start<request.timeout_ms) {
        if ((cell.ms-start)%80==0 && traj_action(t,&pulse,drive_pose(&d),cell.ms,0))return 4;
        drive_step(&d,(vec3){0},1,cell.ms,.010f);
        int16_t sent[4];
        memcpy(sent,d.output.rpm,sizeof sent);
        for(int k=0;k<4;k++)if(abs(sent[k])>2800)return 5;
        feedback(&d,&cell,sent,&sensor);
    }
    out[7]=cell.ms-start;
    out[8]=t->err;
    if (t->state!=T_DONE || d.ekf.hard)return 6;
    /* Score the effect of coast on the *true* contact. The target solver
     * receives the earlier measured pose, before the arm moves. */
    vec3 measured=drive_pose(&d);
    for (int k=0;k<22;k++) feedback(&d,&cell,(int16_t[4]){0},&sensor);
    out[0]=measured.x; out[1]=measured.y; out[2]=measured.w;
    out[3]=cell.q.x; out[4]=cell.q.y; out[5]=cell.q.w;
    out[6]=cell.gap;
    return cell.gap<=0 ? 7 : 0;
}

/* Read-only diagnostics after the real protocol parser and uploader have
 * accepted an entire chain. Evaluate the 17 inlet bounds with the peer's
 * own binary32 Hermite function. Do not reuse the RK planner's mesh. */
int segment_budget(const uint8_t *stream,int size,double *out,int capacity){
    parser_t parser={0};
    drive_reset(&d);
    trajectory_t *t=&d.path;
    received=invalid=0;
    for(int j=0;j<size;j++) r1_feed(&parser,0,*stream++,0,ingest);
    if(invalid || received!=t->head.count+2U || t->state!=T_READY ||
       t->loaded>capacity || t->loaded!=t->head.count)return -1;
    for(unsigned j=0;j<t->loaded;j++,out+=11){
        const traj_seg_t *s=t->seg+j;
        const segment_plan_t *p=t->plan+j;
        if(s->flags&PURE_TURN)return -2;
        float B=0,H=0,K=0;
        for(unsigned i=0;i<=ARC_CELLS;i++){
            vec3 q,v,a;
            hermite(s,(float)i/ARC_CELLS,&q,&v,&a);
            float g=norm(v.x,v.y);
            vec3 b=rotate(mul(v,1.f/g),-q.w);
            H=fmaxf(H,fabsf(v.w)/g);
            B=fmaxf(B,fabsf(b.x)+CHASSIS_SLIDE_RATIO*fabsf(b.y)+ARM_M*fabsf(v.w)/g);
            K=fmaxf(K,fabsf(v.x*a.y-v.y*a.x)/(g*g*g));
        }
        float top=fminf(t->head.max_v,.87f*WHEEL_MAX/B);
        top=fminf(top,t->head.max_w/fmaxf(H,.001f));
        out[0]=p->length;out[1]=fminf(top,sqrtf(.65f/fmaxf(.01f,K)));
        out[2]=1.5f/B;out[3]=B;out[4]=H;out[5]=K;
        out[6]=p->total;out[7]=p->stretch;out[8]=s->v_init;
        out[9]=s->v_final;out[10]=s->v_peak;
    }
    return t->loaded;
}
