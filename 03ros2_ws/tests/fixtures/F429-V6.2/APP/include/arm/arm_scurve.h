#ifndef ARM_SCURVE_H
#define ARM_SCURVE_H

/* Pure kinematics. Units: degrees and seconds, signed in the load frame. */
#include <stdbool.h>

typedef struct {
    float p, v, a, j;
} arm_ref_t;

typedef struct {
    float start, goal, total;
    float duration[7];       /* zero duration is legal, no minimum tick */
    float dir, jerk, peak_a, peak_v;
    float down_jerk;
} arm_scurve_t;

bool arm_scurve_plan(arm_scurve_t *c, float from, float to,
                     float v_max, float a_max, float j_max);
arm_ref_t arm_scurve_at(const arm_scurve_t *c, float seconds);
bool arm_short_drop(arm_scurve_t *c,float from,float to,float vmax);
#endif
