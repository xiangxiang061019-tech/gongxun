#ifndef V6_LADRC_H
#define V6_LADRC_H
#include "nav/motion.h"
typedef struct { float y,d; } leso_t;
typedef struct { leso_t eso[3]; vec3 previous; uint8_t ready; } ladrc_t;
vec3 ladrc(ladrc_t *s,vec3 target,vec3 measured,vec3 sent,float dt,uint8_t valid);
float chassis_ccc(const float prev[4],const float wheels[4],uint32_t age);
#endif
