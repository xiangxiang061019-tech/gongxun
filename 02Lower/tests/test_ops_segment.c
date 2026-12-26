#ifdef TEST_MOTION
/* White-box route rig, like test_trim.c. Supply the accepted route and
 * calibrated estimates at t0, then use the real 50 Hz OPS observer,
 * pending-command predictor, handoffs and outgoing lane protection. */
#include <stdio.h>
#include <assert.h>
#include "segment_route.c"

static void reset_sim(int count,float lag,float side,float gain)
{
    memset(&route,0,sizeof(route));
    route.frame=(map_config_t){0,0,0,-1,1,1,0,0,0,-1.45f,.78f,1.f,.5f,3.2f};
    route.generation=1;
    route.lag_s=lag;
    route.side.gain=gain;
    route.side.lag=side;
    route.yaw_lag_s=.060f;
    route.status.count=(uint8_t)count;
    route.status.state=NAV_RUNNING;
    route.timeout=10000;
}

static segment_vec_t drive(int tick,segment_vec_t p,int stopped)
{
    uint32_t now=20U*(tick+1);
    ops_pose_t sample={.valid=1,.ready=1,.generation=1,.sequence=tick+1,
        .last_pose_ms=now,.raw_x_mm=p.y*1000.f,.raw_y_mm=p.x*1000.f,.yaw_deg=p.yaw/RAD_PER_DEG};
    route.last_packet=now;
    route_output_t out;
    segment_route_tick(&sample,now,1,(uint8_t)stopped,&out);
    return route.status.command;
}

static float slew(float old,float value,float step)
{
    return old+clamp(value-old,step);
}

/* Analytic stop along the wall normal. The robot starts square to the
 * wall. Charge 10 ms extra to cover half of a discrete sweep sample. */
static float cost(float v,float decel)
{
    return v<=0.f ? 0.f : v*(.160f+.5f*v/decel);
}

static int slide_test(int out,int mm,int peak,int accel,int gap,int gain,int delay,int sign,int cold)
{
    const float d=mm*.001f,g=gain*.01f;
    /* A cold leg knows only the controller defaults. The plant keeps
     * its own independent gain and transport delay throughout. */
    reset_sim(out ? 2 : 1,.200f,cold ? .095f : delay*.001f,cold ? 1.45f : g);
    route.part[0]=(ops_segment_t){SEG_SLIDE,{0,0,0},{0,sign*d,0},0,peak*.001f,0,accel*.01f,0};
    route.part[1]=(ops_segment_t){SEG_TURN,{0,sign*d,0},{0,sign*d,1.57079633f},0,2.5f,0,4.f,1.57079633f};
    float q[128]={0},y=0,v=0,min_gap=1.f,over=0.f,top=0.f,tail=0.f;
    int tick,done=0,still=0,max_still=0;
    for (tick=0;tick<110;tick++) {
        segment_vec_t u=drive(tick,(segment_vec_t){0,sign*y,0},fabsf(v)<.004f);
        float request=sign*u.y;
        float closing=out ? -1.f : 1.f;
        float real_gap=gap*.001f+(out ? y : d-y);
        float worst=fmaxf(closing*sign*route.status.velocity.y,closing*v);
        worst=fmaxf(worst,closing*request*g);
        min_gap=fminf(min_gap,real_gap-cost(worst,.95f));
        over=fmaxf(over,y-d);
        if (d-y<.010f) tail=fmaxf(tail,fabsf(v));
        if (route.status.error) break;
        if (route.status.index==1 || route.status.state==NAV_DONE) {done=1; break;}
        if (tick>delay/20+5 && d-y>.006f && fabsf(v)<.003f && fabsf(request)<.005f) still++;
        else still=0;
        if (still>max_still) max_still=still;
        q[tick]=roundf(request*1.45f*(600.f/(.0375f*6.28318531f)))/(1.45f*(600.f/(.0375f*6.28318531f)));
        v=slew(v,tick>=delay/20 ? q[tick-delay/20]*g : 0.f,(.020f*540.f*.0375f*6.28318531f/60.f)*g/1.45f);
        top=fmaxf(top,fabsf(v));
        y+=v*.020f;
#ifdef TRACE
        fprintf(stderr,"%d %.3f %.4f %.4f %.4f %.2f %.3f %.2f\n",tick,1000*y,v,request*g,route.status.velocity.y,route.side.gain,route.side.lag,1000*min_gap);
#endif
    }
    int ok=done && min_gap>=.010f && max_still<=5 &&
           (out || over<=.00001f) && (mm!=100 || tick*20<=(out ? 850 : 1300));
    printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.4f,%.4f,%.5f,%.5f,%d,%d\n",
        out,mm,peak,accel,gap,gain,delay,sign,done,20*tick,1000*min_gap,1000*over,top,tail,max_still*20,ok);
    return ok;
}

static int slides(int cold)
{
    const int mm[]={95,100,102,110,120},g[]={135,160,190,220};
    int ok=1;
    puts("out,mm,peak_mm_s,accel_cm_s2,gap_mm,gain_pct,lag_ms,sign,done,ms,stop_mm,over_mm,peak_mps,tail_mps,stalled_ms,pass");
    for (int out=0;out<=1;out++) for (int i=0;i<5;i++)
        for (int peak=out?250:160;peak<=(out?350:240);peak+=out?25:20)
        for (int a=80;a<=120;a+=20) for (int j=0;j<(cold ? 18 : 4);j++)
        for (int t=60;t<=180;t+=20) for (int s=-1;s<=1;s+=2)
        for (int gap=24;gap<=26;gap+=2)
            ok &= slide_test(out,mm[i],peak,a,gap,cold ? 135+5*j : g[j],t,s,cold);
    return ok;
}

typedef struct {
    int done,err,ms,zero;
    float cte,gap,low,jump,peak_w,dw,max_h;
} bend_result_t;

/* Both paths join the same two points. The stop-turn alternative uses
 * the same map profile and no artificial dwell. Open square extends
 * 0.55 m beyond the legs. Bound the swept footprint by its outer disc. */
static float sweep(segment_vec_t p,segment_vec_t v,float leg,int sign)
{
    float gap=1.f;
    for (int i=0;i<50;i++) {
        float t=fmaxf(0.f,i*.02f+.010f-.150f);
        float x=v.x-clamp(v.x,1.60f*t),y=v.y-clamp(v.y,.95f*t);
        float w=v.yaw-clamp(v.yaw,5.f*t);
        float d=sign*p.y;
        float edge=fminf(fminf(p.x,d),leg-fmaxf(p.x,d));
        gap=fminf(gap,.55f+edge-hypotf(.145f,.140f)-.010f*hypotf(x,y));
        if (!x && !y) break;
        float h=p.yaw+.01f*w;
        p.x+=.02f*(x*cosf(h)-y*sinf(h));
        p.y+=.02f*(y*cosf(h)+x*sinf(h));
        p.yaw+=.02f*w;
    }
    return gap;
}

static bend_result_t bend(int arc,int pct,int sign,int radius,int gain,int delay,
                          int yaw_ms,int yaw_pct,int lateral,int heading,int entry)
{
    const float h=sign*1.57079633f,r=radius*.001f,k=pct*.01f;
    const float leg=1.1f,b=arc ? leg-r : leg;
    const float side=gain*.01f,v=arc ? .48f*k : 0.f;
    reset_sim(3,.001f*delay,.100f,side);
    route.part[0]=(ops_segment_t){SEG_LINE,{0,0,0},{b,0,0},0,k,v,1.95f*k*k,0};
    route.part[1]=(ops_segment_t){arc ? SEG_ARC : SEG_TURN,{b,0,0},{leg,sign*(leg-b),h},
        v,arc ? v : 3.05716f*k,v,(arc ? 1.2f : 5.95f)*k*k,h};
    route.part[2]=(ops_segment_t){SEG_LINE,route.part[1].b,{leg,sign*leg,h},v,k,0,1.95f*k*k,0};
    segment_vec_t p={0},q[540]={{0}},vel={0};
    /* Perturb the physical pose only. Keep the controller's 60 ms prior
     * independent of the plant. The second pass injects the same errors
     * at arc entry so a preceding straight cannot erase the disturbance. */
    int injected=0;
    bend_result_t m={.gap=2.f,.low=1.f};
    for (int i=0;i<500;i++) {
        if (!injected && (!entry || p.x>=b-.0005f)) {
            p.y+=.005f*lateral;
            p.yaw+=1.5f*RAD_PER_DEG*heading;
            injected=1;
        }
        int old=route.status.index;
        q[i]=drive(i,p,hypotf(vel.x,vel.y)<.009f && fabsf(vel.yaw)<.045f);
        int idx=route.status.index;
        m.max_h=fmaxf(m.max_h,fabsf(route.tracking.heading));
        m.err=route.status.error;
        if (m.err) break;
        if (route.status.state==NAV_DONE) {m.ms=i*20; m.done=1; break;}
        float dx=p.x-b,dy=sign*p.y;
        float cross=dx<=0.f ? dy : dy>=r ? p.x-leg : hypotf(dx,dy-r)-r;
        if (arc) {
            m.cte=fmaxf(m.cte,fabsf(cross));
            if (idx==1 || (idx==0 && dx>-.10f) || (idx==2 && dy<r+.20f)) {
                m.low=fminf(m.low,fminf(q[i].x,vel.x));
                if (q[i].x<.005f || vel.x<.005f) m.zero++;
            }
            if (idx==0 && p.x>.01f && dx<=-.1f && (q[i].x<=.005f || vel.x<=.005f)) m.zero++;
            if (idx==2 && dy>=r+.20f && dy<leg-.10f && (q[i].x<=.005f || vel.x<=.005f)) m.zero++;
            if (idx!=old && i) m.jump=fmaxf(m.jump,fabsf(q[i].x-q[i-1].x));
            m.peak_w=fmaxf(m.peak_w,fabsf(q[i].yaw));
            if (i) m.dw=fmaxf(m.dw,fabsf(q[i].yaw-q[i-1].yaw));
            m.gap=fminf(m.gap,sweep(p,vel,leg,sign));
            m.gap=fminf(m.gap,sweep(p,route.status.velocity,leg,sign));
            m.gap=fminf(m.gap,sweep(p,q[i],leg,sign));
        }
#ifdef TRACE
        if (arc) fprintf(stderr,"%d %d %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.2f %.2f %.2f\n",i,idx,p.x,p.y,p.yaw,q[i].x,q[i].y,q[i].yaw,vel.yaw,1000*cross,route.tracking.heading/RAD_PER_DEG,route.lag_s);
#endif
        int x=i-delay/20;
        vel.x=slew(vel.x,x>=0 ? .992f*q[x].x : 0.f,(.020f*540.f*.0375f*6.28318531f/60.f));
        vel.y=slew(vel.y,i>=5 ? side*q[i-5].y : 0.f,(.020f*540.f*.0375f*6.28318531f/60.f));
        vel.yaw=slew(vel.yaw,i>=yaw_ms/20 ? (.01f*yaw_pct)*q[i-yaw_ms/20].yaw : 0.f,.195f*75.f/80.f);
        if (arc && idx==1) vel.y-=sign*(side-1.f)*.016f;
        float theta=p.yaw+.010f*vel.yaw;
        p.x+=.020f*(cosf(theta)*vel.x-sinf(theta)*vel.y);
        p.y+=.020f*(sinf(theta)*vel.x+cosf(theta)*vel.y);
        p.yaw+=.020f*vel.yaw;
    }
    return m;
}

static int bends(void)
{
    const int maps[]={75,85,90,100},gains[]={135,180,220};
    int pass=1;
    puts("pct,turn,radius_mm,gain_pct,delay_ms,done,err,ms,pivot_ms,saved_ms,cte_mm,gap_mm,min_mps,jump_mps,max_w,yaw_step,zero,pass");
    for (int j=0;j<4;j++) for (int s=-1;s<=1;s+=2)
    for (int r=200;r<=240;r+=20) for (int g=0;g<3;g++) for (int lag=120;lag<=240;lag+=60) {
        bend_result_t a=bend(1,maps[j],s,r,gains[g],lag,60,101,0,0,0),b=bend(0,maps[j],s,r,gains[g],lag,60,101,0,0,0);
        int ok=a.done && b.done && !a.err && !b.err && !a.zero &&
               a.cte<.012f && a.gap>=.010f && b.ms-a.ms>=1000 &&
               a.low>=.86f*.0048f*maps[j] && a.jump<=.0321f && a.dw<=.195f;
        printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.5f,%.4f,%.5f,%.5f,%.5f,%.5f,%d,%d\n",
            maps[j],s,r,gains[g],lag,a.done,a.err,a.ms,b.ms,b.ms-a.ms,1000*a.cte,1000*a.gap,
            a.low,a.jump,a.peak_w,a.dw,a.zero,ok);
        pass &= ok;
    }
    return pass;
}

static int yaw_bends(void)
{
    const int maps[]={75,85,90,100};
    int pass=0,count=0;
    puts("pct,sign,radius_mm,yaw_ms,yaw_pct,side_mm,heading_deg,entry,done,err,ms,cte_mm,max_heading_deg,gap_mm,min_mps,jump_mps,max_w,yaw_step,zero,pass");
    for (int j=0;j<4;j++) for (int sign=-1;sign<=1;sign+=2)
    for (int radius=200;radius<=260;radius+=20) for (int ms=60;ms<=160;ms+=20)
    for (int g=85;g<=115;g+=15) for (int y=-1;y<=1;y+=2)
    for (int h=-1;h<=1;h+=2) for (int entry=0;entry<=1;entry++) {
        bend_result_t a=bend(1,maps[j],sign,radius,180,180,ms,g,y,h,entry);
        int ok=a.done && !a.err && !a.zero && a.cte<.025f && a.max_h<=.28f &&
               a.gap>=.010f && a.low>0.f && a.jump<=.0321f && a.dw<=.195f;
        printf("%d,%d,%d,%d,%d,%d,%.1f,%d,%d,%d,%d,%.5f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%d,%d\n",
            maps[j],sign,radius,ms,g,y*5,1.5*h,entry,a.done,a.err,a.ms,1000*a.cte,
            a.max_h/RAD_PER_DEG,1000*a.gap,a.low,a.jump,a.peak_w,a.dw,a.zero,ok);
        pass+=ok;
        count++;
    }
    return count==4608 && pass==count;
}

int main(int argc,char **argv)
{
    if (argc!=2) return 2;
    if (!strcmp(argv[1],"--yaw-bends")) return !yaw_bends();
    if (!strcmp(argv[1],"--slides")) return !slides(0);
    if (!strcmp(argv[1],"--cold")) return !slides(1);
    if (!strcmp(argv[1],"--bends")) return !bends();
    return 2;
}
#else
#include "nav/ops_segment.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static int zero(segment_vec_t c) { return !c.x && !c.y && !c.yaw; }

static void test_corner_guard(void)
{
    const float half=1.57079632679f, r=.22f;
    for (int sign=-1;sign<=1;sign+=2) {
        ops_segment_t line={SEG_LINE,{0,0,0},{1,0,0},0,.75f,.335f,1.096875f,0};
        ops_segment_t arc={SEG_ARC,line.b,{1+r,sign*r,sign*half},.335f,.335f,.335f,.675f,sign*half};
        segment_input_t in={.permitted=1,.previous={.335f,0,0},.velocity={.19f,0,0}};
        segment_vec_t u;
        for (int i=0;i<3;i++) {
            segment_state_t st={.profile=1,.intermediate=1,.speed=.335f,.next=&arc,.next_kind=SEG_ARC};
            in.actual=in.predicted=(segment_vec_t){i ? .995f : .965f,0,i==2 ? sign*.046f : 0.f};
            assert(ops_segment_step(&st,&line,&in,&u)==SEG_TRACKING);
            assert(fabsf(st.normal-.095f)<1.e-6f);
            assert(i==0 ? fabsf(sign*u.yaw-(.19f/r)*(.5f+4.f*(.105f-.035f/.19f)))<.0001f : i==1 ? sign*u.yaw>0.f : sign*u.yaw<=0.f);
        }
        /* With the same heading, a lagging measurement cannot boost
         * feed-forward. An excess must apply opposite feedback. */
        float nominal=.335f/r;
        for (int i=0;i<3;i++) {
            segment_state_t st={.profile=1,.intermediate=1,.speed=.335f};
            float a=.70f;
            in.actual=in.predicted=(segment_vec_t){1+r*sinf(a),sign*r*(1.f-cosf(a)),sign*a};
            in.previous.yaw=sign*nominal;
            in.velocity=(segment_vec_t){.335f,0,sign*nominal*(.5f+.5f*i)};
            assert(ops_segment_step(&st,&arc,&in,&u)==SEG_TRACKING);
            assert(fabsf(u.yaw-in.previous.yaw)<=.18001f);
            if (i<2) assert(fabsf(u.yaw-sign*nominal)<1.e-4f);
            else assert(sign*u.yaw<nominal-.05f);
        }
        arc.initial=arc.final=arc.peak=.24f;
        in.previous=(segment_vec_t){.24f,0,sign*.78f};
        in.velocity=in.previous;
        segment_state_t st={.profile=1,.intermediate=1,.speed=.24f};
        for (int i=14;i>=1;i--) {
            float a=half-i*.021f;
            in.actual=in.predicted=(segment_vec_t){1+r*sinf(a),sign*r*(1.f-cosf(a)),sign*a};
            assert(ops_segment_step(&st,&arc,&in,&u)==SEG_TRACKING);
            assert(fabsf(u.yaw)<=.735f*.24f/r+.00001f);
            assert(fabsf(u.yaw-in.previous.yaw)<=.18001f);
            if (i<11) assert(fabsf(u.yaw)<=fabsf(in.previous.yaw)+1.e-5f);
            in.previous=u;
        }
    }
    puts("PASS measured entry, heading guard, one-sided yaw damping and release");
}

static void test_fast_straight(void)
{
    for (int d=-1;d<=1;d+=2) {
        ops_segment_t path={d<0?SEG_REVERSE:SEG_LINE,{0,0,0},{d*.50f,0,0},0,.50f,0,1.2f,0};
        segment_state_t s={0};
        segment_input_t in={.permitted=1U};
        segment_vec_t cmd;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
        assert(fabsf(d*cmd.x-.024f)<.0001f);
        in.actual.x=in.predicted.x=d*.10f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
        if (d>0) assert(fabsf(cmd.x-.024f)<.0001f);
        else {
            float nominal=-cmd.x;
            assert(fabsf(nominal-.024f)<.0001f);
            for (int side=-1;side<=1;side+=2) {
                in.predicted.y=side*.004f;
                assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
                assert(-cmd.x>0.f && -cmd.x<.28f*nominal);
                in.predicted.y=0.f;
                in.actual.y=side*.004f;
                assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
                assert(-cmd.x>0.f && -cmd.x<.28f*nominal);
                in.actual.y=0.f;
            }
            in.previous.x=-.20f;
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
            assert(fabsf(-cmd.x-.20f-nominal)<.0001f);
            in.previous.x=0.f;
        }
        for (int side=-1;side<=1;side+=2) {
            in.actual.y=in.predicted.y=side*.001f;
            in.velocity.y=0.f;
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
            float at_rest=side*cmd.y;
            assert(at_rest<0.f);
            in.velocity.y=side*.010f;
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
            assert(side*cmd.y<at_rest);
            in.velocity.y=-side*.010f;
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
            assert(side*cmd.y>at_rest);
            in.velocity.y=in.actual.y=in.predicted.y=0.f;
            in.actual.yaw=in.predicted.yaw=side*.01f;
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
            float rate=cmd.yaw*side;
            assert(rate<0.f);
            in.velocity.yaw=-side*.10f;
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
            assert(side*cmd.yaw>rate);
            in.actual.yaw=in.predicted.yaw=in.velocity.yaw=0.f;
        }
        /* Slow measurement runs must keep their original ramp. */
        path.peak=.05f;
        path.accel=.16f;
        in.actual.x=in.predicted.x=0.f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
        assert(fabsf(d*cmd.x-.0032f)<.00001f);
    }
}

static void test_rolling_windows(void)
{
    segment_vec_t cmd;
    for (int sign=-1;sign<=1;sign+=2) {
        float yaw=sign*1.5707963f;
        ops_segment_t part={SEG_TURN,{0,0,0},{0,0,yaw},0,3,0,5.5f,yaw};
        segment_state_t s={.intermediate=1,.next_kind=SEG_LINE};
        segment_input_t in={.permitted=1,.velocity={0,0,sign*.070f}};
        in.actual=in.predicted=(segment_vec_t){.0139f,0,yaw-sign*.0119f};
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_ARRIVED && !s.settling);
        in.velocity.yaw=sign*.0701f;
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_TRACKING && !cmd.x && !cmd.y);
        in.velocity.yaw=0;
        in.actual.yaw=in.predicted.yaw=yaw-sign*.0121f;
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_TRACKING);
        in.actual=in.predicted=(segment_vec_t){.016f,0,yaw};
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_TRACKING && sign*cmd.y>0);
        in.actual.x=in.predicted.x=.025f;
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_LOST);
        s=(segment_state_t){.intermediate=1,.next_kind=SEG_TURN};
        part=(ops_segment_t){SEG_LINE,{0,0,0},{1,0,0},0,1,0,1.8f,0};
        in.actual=in.predicted=(segment_vec_t){.992f,0,0};
        in.velocity.x=.0801f;
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_TRACKING);
        in.velocity.x=.080f;
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_ARRIVED);
        s=(segment_state_t){0};
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_TRACKING);
        s=(segment_state_t){.after_turn=1};
        in.actual=in.predicted=(segment_vec_t){0,0,sign*.034f};
        in.velocity=(segment_vec_t){0,0,sign*.20f};
        assert(ops_segment_step(&s,&part,&in,&cmd)==SEG_TRACKING);
        assert(cmd.x>.025f && sign*cmd.yaw<0);
    }
}

static void test_no_prebrake_rebound(void)
{
    for (int d=-1;d<=1;d+=2) {
        ops_segment_t p={d<0?SEG_REVERSE:SEG_LINE,{0,0,0},{d*2.f,0,0},0,1.f,0,1.95f,0};
        segment_state_t s={.lag_s=.21f};
        segment_input_t in={.permitted=1U};
        segment_vec_t out;
        in.previous.x=in.velocity.x=(float)d;
        for (int i=0;i<44;i++) {
            in.now_ms=in.sample_ms=1000+20*i;
            in.actual.x=d*(.93f+.018f*i);
            in.predicted.x=in.actual.x+d*.20f;
            in.actual.y=in.predicted.y=i%2 ? .005f : .010f;
            assert(ops_segment_step(&s,&p,&in,&out)==SEG_TRACKING);
            if (i<15) assert(fabsf(out.x)>.999f);
            assert(out.x*d>0 && (out.x-in.previous.x)*d<.0001f);
            in.previous=out;
        }
        assert(s.braking && d*out.x<.65f);
    }
}

/* End-to-end scalar profile test. Calibrated command axes use the
 * production wire gains. Apply loss and breakaway to EACH wheel before
 * reconstructing the OPS motion. A turn's distances are wheel travel. */
#define TEST_SPIN (.288f*.78f)
#define TEST_RPM (60.f/(.0375f*6.28318531f))
static segment_vec_t slipping_wheels(segment_vec_t u,float scale)
{
    float x=u.x, y=1.45f*u.y, w=TEST_SPIN*u.yaw;
    float r[4]={x-y-w,x+y+w,x-y+w,x+y-w};
    for (int i=0;i<4;i++) {
        float rpm=roundf(10.f*TEST_RPM*r[i])*.1f*scale;
        r[i]=fabsf(rpm)<3.f ? 0.f : rpm/TEST_RPM;
    }
    return (segment_vec_t){(r[0]+r[1]+r[2]+r[3])*.25f,
        (-r[0]+r[1]-r[2]+r[3])*.25f,(-r[0]+r[1]+r[2]-r[3])*.25f/TEST_SPIN};
}

static float linear_speed(segment_vec_t u)
{
    return hypotf(hypotf(u.x,u.y),TEST_SPIN*u.yaw);
}

static int slip_run(const char *name,ops_segment_t part,int gate,int pivot,int map,int pct,
                    float debt_mm,int lag,int stranded,int csv)
{
    const float dt=.020f;
    float fraction=.01f*map;
    part.peak*=fraction;
    part.accel*=fraction*fraction;
    int spin=part.kind==SEG_TURN;
    float scale=spin ? TEST_SPIN : 1.f;
    float length=spin ? fabsf(part.sweep) : hypotf(part.b.x,part.b.y);
    float dx=part.b.x/length,dy=part.b.y/length,dw=part.sweep/length;
    float debt=debt_mm*.001f/scale;
    segment_state_t s={.profile=1,.map_profile=1,.intermediate=(uint8_t)gate,
        .side_gain=1.45f,.next_kind=pivot ? SEG_TURN : SEG_LINE};
    segment_input_t in={.permitted=1};
    segment_vec_t queue[12]={{0,0,0}},u={0};
    if (stranded) {
        in.actual=(segment_vec_t){(length-debt)*dx,(length-debt)*dy,(length-debt)*dw};
        /* A sub-mm cross error keeps the old pivot fallback from
         * hiding loss of the tangential command on both diagonals. */
        if (part.kind==SEG_ZONE) {
            in.actual.x-=dy*.00085f;
            in.actual.y+=dx*.00085f;
        }
        s.started=1; s.braking=1; s.seen=1; s.progress=length-debt;
        s.remaining=0.f;
    }
    int applied=stranded,slow=0,stall=0,worst=0,low=0,done=0,tick;
    float error=0.f,overshoot=0.f;
    int max_ticks=spin ? 260 : part.kind==SEG_SLIDE ? 180 : 320;
    for (tick=0;tick<max_ticks;tick++) {
        float pos=in.actual.x*dx+in.actual.y*dy+in.actual.yaw*dw;
        float left=(length-pos)*scale*1000.f;
        float ex=part.b.x-in.actual.x,ey=part.b.y-in.actual.y;
        error=spin ? fabsf(left) : hypotf(ex,ey)*1000.f;
        overshoot=fmaxf(overshoot,-left);
        if (!applied && pos>=length*.25f) {
            /* Deliberately exhaust the internal plan early. */
            s.remaining-=debt;
            applied=1;
        }
        in.sample_ms=in.now_ms=20U*(1U+tick);
        in.predicted=in.actual;
        for (int i=0;i<lag;i++) {
            in.predicted.x+=dt*queue[i].x;
            in.predicted.y+=dt*1.45f*queue[i].y;
            in.predicted.yaw+=dt*queue[i].yaw;
        }
        segment_result_t result=ops_segment_step(&s,&part,&in,&u);
        if (result==SEG_ARRIVED) { done=1; break; }
        if (result!=SEG_TRACKING || !isfinite(linear_speed(u))) break;
        segment_vec_t v=slipping_wheels(lag ? queue[0] : u,.01f*pct);
        for (int i=1;i<lag;i++) queue[i-1]=queue[i];
        if (lag) queue[lag-1]=u;
        slow=left>6.f && linear_speed(u)<.005f ? slow+1 : 0;
        stall=left>6.f && linear_speed(v)<.0001f && linear_speed(slipping_wheels(u,.01f*pct))<.0001f ?
              stall+1 : 0;
        if (stall>worst) worst=stall;
        if (slow>low) low=slow;
        in.previous=u; in.velocity=v;
        in.actual.x+=dt*v.x;
        in.actual.y+=dt*v.y;
        in.actual.yaw+=dt*v.yaw;
    }
    float window=spin ? TEST_SPIN*(gate ? 35.f : 7.5f) : (gate ? (pivot ? 9.f : 6.f) : 3.5f);
    int ok=applied && done && error<=window+.001f && overshoot<=window+.001f &&
           low<=5 && worst<=5;
    if (csv) printf("%s,%d,%d,%d,%d,%.1f,%d,%d,%d,%d,%.4f,%.4f,%d,%d,%d\n",
        name,gate,pivot,map,pct,debt_mm,lag*20,stranded,done,tick*20,error,overshoot,low*20,worst*20,ok);
    return ok;
}

static int test_profile_slip(int csv)
{
    const float h=1.57079633f;
    const ops_segment_t cases[]={
        {SEG_ZONE,{0,0,0},{.15f,.09f,0},0,.24f,0,.95f,0},
        {SEG_ZONE,{0,0,0},{.15f,-.09f,0},0,.24f,0,.95f,0},
        {SEG_LINE,{0,0,0},{.96f,0,0},0,1.f,0,1.95f,0},
        {SEG_REVERSE,{0,0,0},{-.96f,0,0},0,.90f,0,1.85f,0},
        {SEG_SLIDE,{0,0,0},{0,.068f,0},0,.20f,0,1.30f,0},
        {SEG_SLIDE,{0,0,0},{0,-.068f,0},0,.20f,0,1.30f,0},
        {SEG_TURN,{0,0,0},{0,0,h},0,3.057f,0,5.95f,h},
        {SEG_TURN,{0,0,0},{0,0,-h},0,3.057f,0,5.95f,-h}
    };
    const char *names[]={"ZONE1","ZONE2","LINE","REVERSE","SLIDE+","SLIDE-","TURN+","TURN-"};
    const float offsets[]={15.f,16.1f,20.f,29.6f,29.9f,30.f,40.f};
    const int maps[]={75,85,90,100};
    int count=0,pass=0;
    if (csv) puts("kind,gate,pivot,map_pct,pct,debt_mm,delay_ms,stranded,arrived,time_ms,error_mm,over_mm,slow_ms,stuck_ms,pass");
    for (int i=0;i<8;i++) for (int g=i<2 ? 1 : 0;g<=1;g++)
        for (int pivot=0;pivot<=(g && cases[i].kind!=SEG_TURN);pivot++)
            for (int m=0;m<4;m++) for (int pct=60;pct<=85;pct+=5)
                for (int d=0;d<7;d++) for (int lag=0;lag<=1;lag++) for (int seed=0;seed<=1;seed++) {
                    int delay=lag ? (cases[i].kind==SEG_TURN ? 2 : cases[i].kind==SEG_SLIDE ? 4 : 10) : 0;
                    pass+=slip_run(names[i],cases[i],g,pivot,maps[m],pct,offsets[d],delay,seed,csv);
                    count++;
                }
    if (!csv) printf("Slip and deadband profiles %d/%d\n",pass,count);
    return pass==count && count==13440;
}

static void test_recovery_interlocks(void)
{
    ops_segment_t part={SEG_ZONE,{0,0,0},{.15f,-.09f,0},0,.18f,0,.534375f,0};
    segment_state_t s={.profile=1,.map_profile=1,.intermediate=1,.next_kind=SEG_TURN,
                       .side_gain=1.45f,.started=1,.seen=1};
    segment_input_t in={.permitted=1,.actual={.125f,-.074f,0}};
    segment_vec_t u;
    in.predicted=in.actual;
    for (int tick=1;tick<=3;tick++) {
        in.now_ms=in.sample_ms=20U*tick;
        assert(ops_segment_step(&s,&part,&in,&u)==SEG_TRACKING);
        assert(s.remaining>0.f && u.x>0.f && u.y<0.f);
        in.previous=u;
    }
    assert(linear_speed(slipping_wheels(u,.60f))>0.f);
    in.permitted=0;
    assert(ops_segment_step(&s,&part,&in,&u)==SEG_INHIBITED && zero(u));
    in.permitted=1;
    in.now_ms+=101U;
    assert(ops_segment_step(&s,&part,&in,&u)==SEG_INHIBITED && zero(u));
    in.sample_ms=in.now_ms;
    in.actual.y+=.05f;
    assert(ops_segment_step(&s,&part,&in,&u)==SEG_LOST && zero(u));
    puts("PASS recovery breakaway and immediate inhibit, stale OPS and tracking loss");
}

/* Immediate 90-degree handoff into the QR straight. Coordinates are the
 * two start lanes in the saved field. The smaller rectangle x=0..2.4,
 * y=.025..0.55 m excludes both the bottom strip and the two upper blocks.
 * Use the circumscribed body disc and check every braking sub-step. */
#define LAUNCH_RAD (3.14159265359f/180.f)
static segment_vec_t advance_pose(segment_vec_t p,segment_vec_t v,float dt)
{
    float a=p.yaw+.5f*dt*v.yaw;
    p.x+=dt*(cosf(a)*v.x-sinf(a)*v.y);
    p.y+=dt*(sinf(a)*v.x+cosf(a)*v.y);
    p.yaw+=dt*v.yaw;
    return p;
}

static float lane_margin(segment_vec_t p)
{
    return fminf(fminf(p.x,2.40f-p.x),fminf(p.y-.025f,.550f-p.y))-hypotf(.145f,.140f);
}

static float stop_axis(float v,float decel,float t)
{
    return copysignf(fmaxf(0.f,fabsf(v)-decel*t),v);
}

static float launch_clearance(segment_vec_t p,segment_vec_t v)
{
    /* Match F429's .15 s reaction and independent 1.6/.95/5 brakes.
     * Subtract half the travelled distance between samples as well. */
    float margin=lane_margin(p);
    float end=.15f+fmaxf(fabsf(v.x)/1.6f,fmaxf(fabsf(v.y)/.95f,fabsf(v.yaw)/5.f));
    for (int i=0;i*.02f<end;i++) {
        float dt=fminf(.02f,end-i*.02f);
        float t=fmaxf(0.f,i*.02f+.5f*dt-.15f);
        segment_vec_t u={stop_axis(v.x,1.6f,t),stop_axis(v.y,.95f,t),stop_axis(v.yaw,5.f,t)};
        segment_vec_t q=advance_pose(p,u,dt);
        margin=fminf(margin,fminf(lane_margin(p),lane_margin(q))-.5f*dt*hypotf(u.x,u.y));
        p=q;
    }
    return margin;
}

static int launch_run(int map,int sign,int angle,int spin,int mask,int loss,int delay,int csv)
{
    float f=map*.01f;
    ops_segment_t part={sign<0 ? SEG_REVERSE : SEG_LINE,{sign<0 ? 2.16f : .24f,.30f,0},
                        {1.20f,.30f,0},0,(sign<0 ? .90f : 1.f)*f,0,
                        (sign<0 ? 1.85f : 1.95f)*f*f,0};
    segment_state_t s={.profile=1,.map_profile=1,.after_turn=1,.side_gain=1.35f,.side_lag=.04f};
    segment_input_t in={.permitted=1,.actual=part.a,.velocity={0,0,spin*.25f}};
    in.actual.yaw=angle*LAUNCH_RAD;
    in.previous=in.velocity;
    float turn=TEST_RPM*TEST_SPIN*in.velocity.yaw;
    float rpm[4]={-turn,turn,turn,-turn};
    float max_h=0.f,max_y=0.f,min_gap=1.f,max_rpm=0.f,v260=0.f,v400=0.f,peak=0.f;
    int done=0,tick;
    for (tick=0;tick<250;tick++) {
        segment_vec_t u;
        in.now_ms=in.sample_ms=20U*(tick+1);
        in.predicted=advance_pose(in.actual,in.previous,.020f*delay);
        max_h=fmaxf(max_h,fabsf(in.actual.yaw)/LAUNCH_RAD);
        max_y=fmaxf(max_y,1000.f*fabsf(in.actual.y-.30f));
        segment_result_t result=ops_segment_step(&s,&part,&in,&u);
        if (result==SEG_ARRIVED) { done=1; break; }
        if (result!=SEG_TRACKING || !isfinite(linear_speed(u))) break;
        if (tick==12) v260=sign*u.x;
        if (tick==19) v400=sign*u.x;
        peak=fmaxf(peak,fabsf(u.x));
        min_gap=fminf(min_gap,launch_clearance(in.actual,in.velocity));
        min_gap=fminf(min_gap,launch_clearance(in.actual,u));
        segment_vec_t w=delay ? in.previous : u;
        float x=w.x,y=1.45f*w.y,z=TEST_SPIN*w.yaw;
        float target[4]={x-y-z,x+y+z,x-y+z,x+y-z};
        for (int i=0;i<4;i++) {
            float r=roundf(10.f*TEST_RPM*target[i])*.1f;
            max_rpm=fmaxf(max_rpm,fabsf(r));
            if (tick<15 && (mask&(1<<i))) r*=1.f-.01f*loss;
            rpm[i]+=fminf(10.8f,fmaxf(-10.8f,r-rpm[i]));
        }
        float k=.25f/TEST_RPM;
        float lateral=k*(-rpm[0]+rpm[1]-rpm[2]+rpm[3])/1.45f;
        in.velocity=(segment_vec_t){.992f*k*(rpm[0]+rpm[1]+rpm[2]+rpm[3]),
            lateral*(fabsf(lateral)>=.035f ? 1.35f : 1.f),
            1.01f*k*(-rpm[0]+rpm[1]+rpm[2]-rpm[3])/TEST_SPIN};
        in.actual=advance_pose(in.actual,in.velocity,.02f);
        in.previous=u;
    }
    int ok=done && max_h<4.f && max_y<12.f && min_gap>=.004f && max_rpm<=280.f &&
           peak<=part.peak+.00001f && v260>0.f && v400>0.f &&
           (map!=75 || (v260<=.30f && v400<=.44f && v400>=.28f));
    if (csv) printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.2f,%d\n",
        map,sign,angle,spin,mask,loss,20*delay,done,tick*20,v260,v400,peak,max_h,max_y,min_gap*1000.f,max_rpm,ok);
    return ok;
}

/* Hold feedback fixed for eighteen ticks to isolate each rise constraint.
 * The separate moving-wheel sweep below exercises the closed loop. */
static float launch_accel(int sign,float pos,float cross,float ahead,float angle,float rate,int brake)
{
    ops_segment_t part={sign<0 ? SEG_REVERSE : SEG_LINE,{0,0,0},{sign*1.f,0,0},
                        0,1.f,0,1.95f,0};
    segment_state_t s={.profile=1,.map_profile=1,.after_turn=1,.speed=brake ? .55f : 0.f};
    segment_input_t in={.permitted=1,.actual={sign*pos,cross,angle},
                        .predicted={sign*pos,ahead,angle},.velocity={0,0,rate}};
    segment_vec_t u;
    for (unsigned i=1;i<=18;i++) {
        in.now_ms=in.sample_ms=i*20;
        assert(ops_segment_step(&s,&part,&in,&u)==SEG_TRACKING);
        assert(s.acceleration<=part.accel+.00001f);
        in.previous=u;
    }
    return s.acceleration;
}

/* One common 60 ms period of the 20/30 ms clocks. Check both signs
 * at speed, including a stop that already needs the negative jerk ramp. */
static void test_map_jerk(void)
{
    for (int sign=-1;sign<=1;sign+=2) for (int stop=0;stop<2;stop++) {
        ops_segment_t part={sign<0 ? SEG_REVERSE : SEG_LINE,{0,0,0},{sign*2.f,0,0},
                            0,1.f,0,1.95f,0};
        segment_state_t s={.profile=1,.map_profile=1,.speed=.50f};
        segment_input_t in={.permitted=1};
        segment_vec_t u;
        for (unsigned i=1;i<=3;i++) {
            in.actual.x=in.predicted.x=sign*(stop ? 1.93f : .40f);
            in.sample_ms=in.now_ms=20U*i;
            float a=s.acceleration;
            assert(ops_segment_step(&s,&part,&in,&u)==SEG_TRACKING);
            assert(fabsf(s.acceleration-a-(stop ? -.1100f : .1100f))<.00001f);
            assert(sign*u.x>0.f && sign*u.x<=part.peak);
            in.previous=u;
        }
        assert(s.braking==stop);
        in.permitted=0;
        assert(ops_segment_step(&s,&part,&in,&u)==SEG_INHIBITED);
        assert(u.x==0.f && u.y==0.f && u.yaw==0.f);
    }
    puts("PASS 60 ms straight and reverse ramps, braking and immediate inhibit");
}

static void test_launch_limits(void)
{
    float launch=launch_accel(1,0,0,0,0,0,0);
    float clear=launch_accel(1,.12f,0,0,0,0,0);
    float back=launch_accel(-1,0,0,0,0,0,0);
    assert(fabsf(launch-.70f*540.f/TEST_RPM)<.0001f && clear>1.94f);
    assert(fabsf(back-.59f*540.f/TEST_RPM)<.0001f && back<launch);
    assert(launch_accel(-1,0,.004f,0,0,0,0)<.35f);
    assert(launch_accel(-1,0,0,-.004f,0,0,0)<.35f);
    assert(launch_accel(-1,0,0,0,.060f,0,0)<back*.7f);
    assert(launch_accel(1,0,0,0,0,-.25f,0)<launch*.80f);
    float stop=launch_accel(1,.96f,0,0,0,0,1);
    assert(stop< -1.17f && fabsf(stop-launch_accel(1,.96f,0,0,.06f,.5f,1))<.00001f);
    puts("PASS measured launch release, reverse and yaw reserves, unchanged negative limit");
}

static int test_launch(int csv)
{
    const int maps[]={75,85,90,100},masks[]={1,2,4,8,9,6};
    int count=0,pass=0;
    if (csv) puts("map_pct,sign,angle_deg,spin_sign,mask,loss_pct,delay_ms,arrived,ms,v260,v400,peak,heading_deg,cte_mm,clearance_mm,rpm,pass");
    for (int m=0;m<4;m++) for (int d=-1;d<=1;d+=2) for (int lag=0;lag<=1;lag++) {
        pass+=launch_run(maps[m],d,0,0,0,0,lag,csv);
        count++;
        for (int angle=-2;angle<=2;angle+=4) for (int spin=-1;spin<=1;spin+=2)
            for (int j=0;j<6;j++) for (int loss=30;loss<=50;loss+=10) {
                pass+=launch_run(maps[m],d,angle,spin,masks[j],loss,lag,csv);
                count++;
            }
    }
    if (!csv) printf("Asymmetric wheel launches %d/%d\n",pass,count);
    return pass==count && count==1168;
}

int main(int argc,char **argv)
{
    if (argc>1 && !strcmp(argv[1],"--launch-csv")) return test_launch(1) ? 0 : 1;
    if (argc>1) return test_profile_slip(1) ? 0 : 1;
    assert(test_profile_slip(0));
    test_launch_limits();
    test_map_jerk();
    assert(test_launch(0));
    test_recovery_interlocks();
    test_no_prebrake_rebound();
    test_rolling_windows();
    test_corner_guard();
    test_fast_straight();
    segment_state_t s = {0};
    const float half = 1.57079633f;
    ops_segment_t path = {SEG_LINE, {0,0,0}, {1,0,0}, 0,.6f,0,1.15f,0};
    segment_input_t in = {.permitted=1U};
    segment_vec_t cmd;
    in.predicted = in.actual = (segment_vec_t){.32f,.009f,.02f};
    assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_TRACKING);
    assert(fabsf(s.progress-.32f) < .00001f && cmd.x>0 && cmd.y<0 && cmd.yaw<0);
    in.sample_ms = in.now_ms = 500U;
    assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_TRACKING);
    assert(fabsf(s.progress-.32f) < .00001f);
    in.actual.y = .026f;
    assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_LOST && zero(cmd));
    in.actual.y = 0;
    in.now_ms += 101U;
    assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_INHIBITED && zero(cmd));
    in.sample_ms = in.now_ms;
    in.permitted = 0;
    assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_INHIBITED && zero(cmd));
    in.permitted = 1;
    in.actual.x = NAN;
    assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_INVALID && zero(cmd));
    in=(segment_input_t){.permitted=1U,.actual={.997f,0,0},.predicted={.998f,0,0},
        .velocity={.018f,0,0},.previous={.013f,0,0}};
    assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && zero(cmd) && !s.settling);

    for (int sign=-1;sign<=1;sign+=2) {
        /* Heading compensation belongs to the body transform only once. */
        path = (ops_segment_t){SEG_LINE,{0,0,0},{1,0,0},0,.6f,0,1.15f,0};
        s = (segment_state_t){0};
        in = (segment_input_t){.permitted=1U};
        in.predicted = in.actual = (segment_vec_t){.30f,0,sign*.06f};
        in.previous.x=.50f;
        for (unsigned n=0; n<20; ++n) {
            in.now_ms=in.sample_ms=20U*n;
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING);
            assert(fabsf(cmd.y*cosf(.06f)+sign*cmd.x*sinf(.06f))<.0001f);
            assert(fabsf(cmd.yaw-in.previous.yaw)<.091f);
            in.previous=cmd;
        }
        in = (segment_input_t){.permitted=1U};
        s = (segment_state_t){0};
        path = (ops_segment_t){SEG_ARC,{0,0,0},{.24f,sign*.24f,sign*half},
                               .12f,.168f,.09f,.13f,sign*half};
        in.predicted = in.actual = (segment_vec_t){.16970563f,sign*.07029437f,sign*half*.5f};
        in.previous.x=.12f;
        assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_TRACKING);
        assert(fabsf(s.cross)<.00001f && fabsf(s.progress-.12f*half)<.00001f);
        assert(sign*cmd.yaw>0 && cmd.x>0 && fabsf(cmd.y)<.00001f);
        s = (segment_state_t){0};
        path = (ops_segment_t){SEG_TURN,{0,0,0},{0,0,sign*half*2},0,1.2f,0,2.2f,sign*half*2};
        in = (segment_input_t){.permitted=1U};
        assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_TRACKING);
        assert(sign*cmd.yaw>0 && !cmd.x && !cmd.y);
        path.b.x=.05f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_INVALID && zero(cmd));
        path.b.x=0;
        in.actual.x=in.predicted.x=.003f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && sign*cmd.yaw>0 && !cmd.x && !cmd.y);
        in.velocity.x=.08f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && zero(cmd));
        /* Reproduce the loaded clockwise pivot: 10 mm centre drift and
         * 0.2 deg residual yaw. A zero/tiny spin cycle starved translation. */
        in=(segment_input_t){.permitted=1U};
        s=(segment_state_t){0};
        path.sweep=path.b.yaw=sign*half*.5f;
        in.actual=in.predicted=(segment_vec_t){.010f,0.f,path.sweep+sign*.00349f};
        in.previous.yaw=.0262f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && zero(cmd));
        in.previous=cmd;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && !cmd.yaw);
        assert(hypotf(cmd.x,cmd.y)>.005f);
        in.previous=cmd;
        in.actual.yaw=in.predicted.yaw=path.sweep+sign*.02f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && zero(cmd));
        in.previous=(segment_vec_t){0,0,-sign*.20f};
        in.velocity.x=.014f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && !cmd.x && !cmd.y && cmd.yaw);
        in=(segment_input_t){.permitted=1U};
        s = (segment_state_t){0};
        path = (ops_segment_t){SEG_SLIDE,{0,0,0},{0,sign*.068f,0},0,.055f,0,.32f,0};
        assert(ops_segment_step(&s,&path,&in,&cmd) == SEG_TRACKING);
        assert(sign*cmd.y>0 && !cmd.x && !cmd.yaw);
        in.actual.y=sign*.063f;
        in.predicted.y=sign*.071f;
        assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && zero(cmd));
        in.actual=in.predicted=path.b;
        for (int i=0; i<10; ++i)
            assert(ops_segment_step(&s,&path,&in,&cmd)==SEG_TRACKING && zero(cmd));
        for (int i=1;i<6;++i) {
            in.now_ms=in.sample_ms=i*20U;
            assert(ops_segment_step(&s,&path,&in,&cmd)==(i==5?SEG_ARRIVED:SEG_TRACKING));
            assert(zero(cmd));
        }
    }
    for (int sign=-1;sign<=1;sign+=2) {
        const float half=1.57079632679f;
        ops_segment_t arc={SEG_ARC,{0,0,0},{.24f,sign*.24f,0},.42f,.42f,.42f,.80f,sign*half};
        assert(ops_segment_locked(&arc));
        assert(fabsf(ops_segment_tangent(&arc,0))<1e-5f);
        assert(fabsf(ops_segment_tangent(&arc,1)-sign*half)<1e-5f);
        segment_state_t s={.intermediate=1U};
        segment_input_t in={.permitted=1U};
        segment_vec_t cmd;
        for (int j=0;j<20;j++) {
            float theta=j*half/20.f;
            in.actual=in.predicted=(segment_vec_t){.24f*sinf(theta),sign*.24f*(1.f-cosf(theta)),0};
            assert(ops_segment_step(&s,&arc,&in,&cmd)==SEG_TRACKING);
            assert(fabsf(cmd.x-.42f*cosf(theta))<1e-5f);
            assert(fabsf(cmd.y-sign*.42f*sinf(theta))<1e-5f);
            assert(!cmd.yaw && fabsf(s.cross)<1e-6f);
            assert(fabsf(s.progress-.24f*theta)<1e-5f);
        }
        in.actual=in.predicted=arc.b;
        assert(ops_segment_step(&s,&arc,&in,&cmd)==SEG_ARRIVED);
        ops_segment_t slide={SEG_SLIDE,arc.b,{.24f,sign*.8f,0},.42f,.48f,0,1.10f,0};
        s=(segment_state_t){0};
        assert(ops_segment_step(&s,&slide,&in,&cmd)==SEG_TRACKING);
        assert(sign*cmd.y>=.42f && cmd.x==0.f && cmd.yaw==0.f);
        arc.b.yaw=.01f;
        assert(ops_segment_step(&s,&arc,&in,&cmd)==SEG_INVALID);
    }
    puts("PASS OPS segment projection, signs, delayed braking, pose freshness and control handoff");
}
#endif
