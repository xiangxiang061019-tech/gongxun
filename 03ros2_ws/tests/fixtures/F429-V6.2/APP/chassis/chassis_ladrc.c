#include "chassis/ladrc.h"

/* y'=32(u-y)+d. Exact ZOH posterior, double pole exp(-40 dt). */
static float axis(leso_t *s,float target,float y,float u,float a,float pole,float maximum)
{
    float h=(1-a)/32.f;
    float prior=a*s->y+(1-a)*u+h*s->d;
    float innovation=y-prior;
    s->y=prior+(1-pole*pole/a)*innovation;
    s->d=clip(s->d+sq(1-pole)*innovation/h,-maximum,maximum);
    float band=fminf(.035f*fabsf(target),maximum/32.f);
    return target+clip(-s->d/32.f+.06f*(target-s->y),-band,band);
}

vec3 ladrc(ladrc_t *s,vec3 target,vec3 measured,vec3 sent,float dt,uint8_t valid)
{
    if(!valid || !(dt>=.005f && dt<=.06f)) { *s=(ladrc_t){0}; return target; }
    if(!s->ready) {
        s->eso[0].y=measured.x; s->eso[1].y=measured.y; s->eso[2].y=measured.w;
        s->ready=1;
    }
    float a=dt==.010f ? .7261490371f:expf(-32.f*dt);
    float p=dt==.010f ? .6703200460f:expf(-40.f*dt);
    float ax=clip((target.x-s->previous.x)/dt,-2.1f,2.1f);
    float ay=clip((target.y-s->previous.y)/dt,-1.3f,1.3f);
    s->previous=target;
    vec3 out={axis(s->eso,target.x,measured.x,sent.x,a,p,1.80f),
              axis(s->eso+1,target.y,measured.y,sent.y,a,p,1.60f),
              axis(s->eso+2,target.w,measured.w,sent.w,a,p,4.60f)};
    /* Load transfer is deterministic. Never clamp it as a disturbance. */
    out.y+=CHASSIS_CG_SIDE_AX*ax;
    out.w+=CHASSIS_CG_YAW_AX*ax+CHASSIS_CG_YAW_AY*ay;
    return out;
}

float chassis_ccc(const float prev[4],const float wheels[4],uint32_t age)
{
    if(age>60U) return 0;
    float e=(prev[0]-wheels[0])+(prev[1]-wheels[1])-(prev[2]-wheels[2])-(prev[3]-wheels[3]);
    return clip(.24f*.25f*e,-.012f,.012f);
}
