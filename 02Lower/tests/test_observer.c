/* In-translation-unit harness for the actual static observer. */
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include "segment_route.c"
#ifdef _WIN32
#define EXPORT_OBS __declspec(dllexport)
#else
#define EXPORT_OBS
#endif
EXPORT_OBS void start_observer(void)
{
    memset(&route,0,sizeof(route));
    route.frame.x_sign=-1.f;
    route.frame.y_sign=1.f;
    route.frame.yaw_sign=1.f;
}
EXPORT_OBS int push_obs(uint32_t t,uint32_t n,uint32_t now,uint32_t gen,
                        float x,float y,float yaw,float *result)
{
    ops_pose_t sample={.valid=1,.ready=1,.generation=gen,.sequence=n,
        .last_pose_ms=t,.raw_x_mm=y*1000.f,.raw_y_mm=x*1000.f,.yaw_deg=yaw/RAD_PER_DEG};
    int rc=observe(&sample,now);
    result[0]=route.status.velocity.x;
    result[1]=route.status.velocity.y;
    result[2]=route.status.velocity.yaw;
    return rc;
}
EXPORT_OBS void observer_cases(void)
{
    float v[3];
    start_observer();
    assert(!push_obs(32,UINT32_MAX,33,1,0,0,0,v));
    assert(!push_obs(48,0,50,1,.020f,0,0,v));
    assert(fabsf(v[0]-.4f)<.0001f);
    assert(!push_obs(48,0,60,1,.020f,0,0,v) && fabsf(v[0]-.4f)<.0001f);
    assert(!push_obs(91,2,99,1,.060f,0,0,v));
    assert(fabsf(v[0]-(.4f+.6f*40.f/70.f))<.0001f);
    assert(push_obs(193,7,195,1,.1f,0,0,v)==NAV_TRACK_LOST);
    assert(push_obs(91,2,192,1,.1f,0,0,v)==NAV_WAIT_POSE);
    assert(push_obs(100,3,101,2,.1f,0,0,v)==NAV_WAIT_POSE);
    assert(derivative_ms(16,1)==20U && derivative_ms(35,1)==20U);
    assert(derivative_ms(36,1)==36U && derivative_ms(87,5)==100U);
    assert(derivative_ms(99,6)==99U && derivative_ms(25,0)==25U);
    assert(derivative_ms(19,UINT32_MAX)==19U);
    for(unsigned gap=1;gap<=5;++gap){
        start_observer();
        uint32_t t=0xffffffe0U;
        for(unsigned i=0;i<100;++i) {
            uint32_t ms=t+i*20U+(i%5==1?gap:0U);
            assert(!push_obs(ms,i,ms+14,5,i*.020f,0,0,v));
            if (i>20) assert(fabsf(v[0]-1.f)<.0001f);
        }
    }
}
