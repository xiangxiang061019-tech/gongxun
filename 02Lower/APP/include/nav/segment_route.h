#ifndef SEGMENT_ROUTE_H
#define SEGMENT_ROUTE_H

#include "nav/ops_segment.h"
#include "ops/ops_link.h"

/* Separate from the legacy sampled-point upload. SI, ROS map, signed sweep. */
enum { ROUTE_BEGIN=0x48, ROUTE_PART, ROUTE_COMMIT, ROUTE_START, ROUTE_PULSE,
       ROUTE_REPORT=0x8C, ROUTE_VERSION=2, ROUTE_CAPACITY=24, ROUTE_REPORT_BYTES=68 };

typedef struct {
    uint32_t token, tick;
    uint8_t state, error, index, count;
    float progress, cross, heading;
    segment_vec_t pose, velocity, command;
    segment_diag_t diag;
    uint16_t ops_age_ms;
} route_report_t;

typedef struct {
    float forward_mm_s, left_mm_s, yaw_deg_s;
    /* Local differential wheel gains for fixed-centre pivots only. */
    float balance_fl, balance_fr;
    uint8_t intermediate; /* advisory only, never overrides a stop */
    uint8_t slide; /* Local to ChassisTask. Never part of ROUTE_REPORT. */
} route_output_t;

/* All mutation happens in ChassisTask. No UART callbacks call this API. */
uint8_t segment_route_busy(void);
uint8_t segment_route_command(uint8_t op, const uint8_t *p, uint16_t len,
                              uint32_t received, uint8_t stationary);
void segment_route_cancel(uint8_t error);
void segment_route_wheel_mismatch(uint8_t mismatch);
void segment_route_tick(const ops_pose_t *ops, uint32_t now, uint8_t allowed,
                        uint8_t stopped, route_output_t *out);
void segment_route_snapshot(route_report_t *report);
void segment_route_encode(const route_report_t *report, uint8_t *payload);
#endif
