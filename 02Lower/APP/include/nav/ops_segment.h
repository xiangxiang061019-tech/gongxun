#ifndef OPS_SEGMENT_H
#define OPS_SEGMENT_H

#include <stdint.h>

/* Segment executor. Coordinates are calibrated ROS map metres/radians.
 * The simulator and the MCU must each use ONE map transform and ONE output
 * conversion. No access to UART, global mission state or wheel drivers here. */
typedef struct { float x, y, yaw; } segment_vec_t;
typedef enum {
    SEG_LINE, SEG_REVERSE, SEG_ARC, SEG_TURN, SEG_SLIDE, SEG_ZONE
} segment_kind_t;

typedef struct {
    segment_kind_t kind;
    segment_vec_t a, b;
    float initial, peak, final, accel;
    float sweep; /* signed, preserves the planner's direction across +/-pi */
} ops_segment_t;

typedef struct {
    segment_vec_t actual, predicted, velocity, previous;
    uint32_t sample_ms, now_ms;
    uint8_t permitted;
} segment_input_t;

typedef struct {
    float progress, cross, heading;
    uint32_t settle_start, last_sample;
    uint8_t settling, seen;
    /* Zero-initialized standalone paths are precision stops. Route owns lookahead. */
    uint8_t intermediate, after_turn, pivot_entry;
    segment_kind_t next_kind;
    float lag_s;
    const ops_segment_t *next;
    float side_gain, side_lag, normal, speed;
    uint8_t rolling, braking;
    /* Only the signed yaw coefficient (rad/m) survives a segment change.
     * Both angular rates below belong to this straight only (rad/s). */
    float yaw_bias_per_m, heading_int, yaw_assist;
    /* Scheduled body motion only. Reset on every part or cancelled route. */
    float acceleration, remaining;
    uint8_t profile, started, map_profile;
} segment_state_t;

typedef enum {
    SEG_TRACKING, SEG_ARRIVED, SEG_INVALID, SEG_LOST, SEG_INHIBITED
} segment_result_t;

enum { SEG_LIMIT_CROSS=1, SEG_LIMIT_HEADING=2, SEG_LIMIT_BRAKE=4,
       SEG_LIMIT_LANE=8, SEG_LIMIT_WHEELS=16, SEG_LIMIT_AXIS=32 };
typedef struct { float predicted_cross; uint16_t limits; } segment_diag_t;

/* One ramp for the turn scheduler and its yaw lag estimator. */
float ops_turn_accel(const segment_state_t *state,const ops_segment_t *path);
int ops_segment_locked(const ops_segment_t *path);
float ops_segment_tangent(const ops_segment_t *path, int end);
segment_result_t ops_segment_track(segment_state_t *state, const ops_segment_t *path,
                                   const segment_input_t *input, segment_vec_t *cmd,
                                   segment_diag_t *diag);

/* A standalone step has no successor. Route supplies checked junctions. */
segment_result_t ops_segment_step(segment_state_t *state, const ops_segment_t *path,
                                  const segment_input_t *input, segment_vec_t *cmd);

#endif
