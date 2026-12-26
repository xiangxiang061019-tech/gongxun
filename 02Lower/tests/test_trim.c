/* Host-only. Pull in the same observer tests as R1-Brake. No HAL or UART. */
#include <stdio.h>
#include "test_observer.c"

static void check_assist(int sign)
{
    ops_segment_t line={sign>0 ? SEG_LINE : SEG_REVERSE,{0,0,0},{sign*2.f,0,0},
                          0,.65f,0,1.10f,0};
    segment_state_t s={.yaw_bias_per_m=-.085f};
    segment_input_t in={.permitted=1U};
    segment_vec_t u;
    for (int k=0;k<40;k++) {
        in.sample_ms=in.now_ms=(k+1)*20U;
        assert(ops_segment_step(&s,&line,&in,&u)==SEG_TRACKING);
        assert(sign*u.x>0.f && fabsf(u.yaw+.085f*u.x)<1.e-6f);
        in.previous=u;
    }
    /* An estimator change is not the previous tick's feedback residual. */
    s.yaw_bias_per_m=.18f;
    in.now_ms=in.sample_ms+=20U;
    assert(ops_segment_step(&s,&line,&in,&u)==SEG_TRACKING);
    assert(fabsf(u.yaw-.18f*u.x)<1.e-6f);
    in.actual.yaw=in.predicted.yaw=-sign*.04f;
    for (int k=0;k<120;k++) {
        in.previous=u;
        in.sample_ms+=20U; in.now_ms=in.sample_ms;
        assert(ops_segment_step(&s,&line,&in,&u)==SEG_TRACKING);
        assert(fabsf(s.heading_int)<=.045f);
    }
    assert(sign*s.heading_int>.0449f);
    s.braking=1U;
    float held=s.heading_int;
    in.sample_ms+=20U; in.now_ms=in.sample_ms;
    assert(ops_segment_step(&s,&line,&in,&u)==SEG_TRACKING);
    assert(s.heading_int==held);
    in.actual.yaw=in.predicted.yaw=0.f;
    in.previous=(segment_vec_t){sign*.125f,0,0};
    assert(ops_segment_step(&s,&line,&in,&u)==SEG_TRACKING);
    assert(fabsf(s.yaw_assist-.18f*u.x)<.023f);
    in.sample_ms+=80U; in.now_ms=in.sample_ms;
    assert(ops_segment_step(&s,&line,&in,&u)==SEG_TRACKING && s.heading_int==0.f);
    s.heading_int=.03f;
    in.actual.x=in.predicted.x=line.b.x-sign*.007f;
    assert(ops_segment_step(&s,&line,&in,&u)==SEG_TRACKING);
    assert(u.yaw==0.f && s.heading_int==0.f && s.yaw_assist==0.f);
    in.previous=(segment_vec_t){0};
    in.actual=in.predicted=line.b;
    for (int i=0;i<6;i++) {
        in.sample_ms+=20U; in.now_ms=in.sample_ms;
        assert(ops_segment_step(&s,&line,&in,&u)==(i==5 ? SEG_ARRIVED : SEG_TRACKING));
        assert(!u.yaw && !u.x && !u.y);
    }
}

static void check_identification(int sign)
{
    start_observer();
    ops_segment_t p={.kind=sign>0 ? SEG_LINE : SEG_REVERSE};
    route.status.velocity.x=sign*.6f;
    route.lag_s=.20f;
    route.yaw_lag_s=.06f;
    for(unsigned j=0;j<HISTORY;j++)
        route.history[j]=(segment_vec_t){sign*.6f,0.f,-sign*.051f};
    route.history[0].yaw=1.2f; /* Newest command is not the measured one. */
    identify_yaw(&p,0); identify_yaw(&p,101);
    route.tracking.braking=1; identify_yaw(&p,20); route.tracking.braking=0;
    route.status.velocity.x=.249f; identify_yaw(&p,20); route.status.velocity.x=sign*.6f;
    route.status.velocity.yaw=.151f; identify_yaw(&p,20); route.status.velocity.yaw=0.f;
    route.tracking.heading=-.081f; identify_yaw(&p,20); route.tracking.heading=0.f;
    for (int k=SEG_ARC;k<=SEG_ZONE;k++) {
        ops_segment_t other={.kind=(segment_kind_t)k};
        identify_yaw(&other,20);
    }
    assert(route.yaw_fit==0.f && route.yaw_bias_per_m==0.f);
    for (int i=0;i<100;i++) identify_yaw(&p,20);
    assert(fabsf(route.yaw_bias_per_m+.085f)<1.e-4f);
    /* A compensating heading rate does not produce forecast rotation. */
    route.history[0]=route.history[1];
    route.status.command=route.history[0];
    route.part[0]=p;
    segment_vec_t q=forecast(&route.status);
    assert(fabsf(q.yaw)<1.e-5f && q.x*sign>.11f);
    for(unsigned j=0;j<HISTORY;j++)
        route.history[j]=(segment_vec_t){0,0,.5f};
    route.part[0].kind=SEG_TURN;
    route.status.command=route.history[0];
    q=forecast(&route.status);
    assert(fabsf(q.yaw-.03f)<1.e-5f);
    for(unsigned j=0;j<HISTORY;j++) route.history[j]=(segment_vec_t){sign*.6f,0,1.f};
    for (int i=0;i<120;i++) {
        identify_yaw(&p,20);
        assert(fabsf(route.yaw_bias_per_m)<=.18f);
    }
    assert(sign*route.yaw_bias_per_m>.179f);
    uint8_t data[66]={0};
    const float cfg[]={0,0,0,-1,-1,1,0,0,0,-1.45f,.78f,1,.5f,3.2f};
    data[4]=ROUTE_VERSION; data[5]=1;
    rk_protocol_write_u32(data+6,10000U);
    for(int i=0;i<14;i++) send_float(data+10+4*i,cfg[i]);
    route.status.state=NAV_DONE;
    route.generation=7;
    route.sample=100U;
    assert(begin(data,sizeof(data),101U,110U)==NAV_OK);
    assert(sign*route.yaw_bias_per_m>.179f);
    float v[3];
    assert(push_obs(120,1,121,7,0,0,0,v)==NAV_OK && sign*route.yaw_bias_per_m>.179f);
    assert(push_obs(140,2,141,8,0,0,0,v)==NAV_WAIT_POSE);
    assert(route.yaw_bias_per_m==0.f && route.yaw_fit==0.f);
}

static void check_zone(int sign)
{
    ops_segment_t p={SEG_ZONE,{0,0,0},{-.14845f,sign*.092f,0},0,.09f,0,.26f,0};
    segment_input_t in={.permitted=1U,.actual={-.134f,sign*.082f,0},
       .predicted={-.140f,sign*.087f,0},.previous={-.063f,sign*.019f,0}};
    segment_state_t state={.speed=.09f,.side_gain=1.5f,.lag_s=.2f,.side_lag=.2f,
                           .yaw_bias_per_m=.17f,.heading_int=.04f};
    segment_state_t calm=state;
    segment_vec_t u,ref;
    assert(ops_segment_step(&calm,&p,&in,&ref)==SEG_TRACKING);
    in.velocity.y=sign*.078f;
    assert(ops_segment_step(&state,&p,&in,&u)==SEG_TRACKING);
    assert(!state.heading_int && !u.yaw && fabsf(u.x)<.035f);
    assert(sign*u.y>=0 && fabsf(u.y)<fabsf(ref.y) && fabsf(u.y)<.012f);
    calm=(segment_state_t){.intermediate=1U,.speed=.09f,.side_gain=1.5f};
    assert(ops_segment_step(&calm,&p,&in,&ref)==SEG_TRACKING);
    assert(fabsf(ref.x)>fabsf(u.x));
}

int main(void)
{
    observer_cases();
    for (int d=-1;d<=1;d+=2) {
        check_assist(d);
        check_identification(d);
        check_zone(d);
    }
    puts("PASS observer, signed assist, residual slew, integral/reset/fade, generation, forecast, gates, return slip");
    return 0;
}
