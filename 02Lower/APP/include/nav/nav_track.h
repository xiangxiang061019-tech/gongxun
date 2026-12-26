#ifndef NAV_TRACK_H
#define NAV_TRACK_H

#include <stdint.h>
#include "nav/nav_yaw_control.h"
#include "ops/ops_link.h"

enum {
    NAV_CMD_ALIGN = 0x40, NAV_CMD_BEGIN, NAV_CMD_DATA, NAV_CMD_COMMIT,
    NAV_CMD_START, NAV_CMD_STOP, NAV_CMD_ACK, NAV_CMD_ESTOP
};
enum { NAV_IDLE, NAV_RECEIVING, NAV_READY, NAV_RUNNING, NAV_DONE, NAV_STOPPED, NAV_ERROR };
enum {
    NAV_OK, NAV_BAD_PACKET, NAV_BUSY, NAV_BAD_ID, NAV_BAD_ORDER, NAV_BAD_CRC,
    NAV_WAIT_POSE, NAV_NOT_AT_START, NAV_TRACK_LOST, NAV_TIMED_OUT, NAV_INHIBITED,
    NAV_NO_CONVERGENCE, NAV_RECOVERY_LIMIT
};
#define NAV_SAMPLE_BYTES       8U
#define NAV_CHUNK_MAX          11U
#define NAV_MAX_POINTS         512U
#define NAV_UPLOAD_VERSION     1U
#define NAV_POSE_FRESH_MS      100U

typedef struct { float forward, left, yaw; } nav_output_t;
typedef struct {
    float x, y, yaw;
    uint16_t id, count, index;
    uint8_t state, error, calibrated, pose_valid;
    uint8_t at_stop;
} nav_snapshot_t;

/* ChassisTask owns the route, the OPS frame transform and the tracker. */
void nav_track_init(void);
void nav_track_observe(const ops_pose_t *raw, uint32_t now);
uint8_t nav_track_command(uint8_t op, const uint8_t *p, uint16_t len, uint32_t now, uint8_t stationary);
/* Local one-key start: uses the already stored route and current alignment. */
uint8_t nav_track_start_local(uint32_t now, uint8_t stationary);
void nav_track_update(uint32_t now, uint8_t allowed, uint8_t stopped, nav_output_t *out);
void nav_track_cancel(void);
uint8_t nav_track_running(void);
void nav_track_snapshot(nav_snapshot_t *out);
#ifdef TEST_RK_DMA_QUEUE
void nav_track_yaw_debug(nav_yaw_control_debug_t *out);
#endif

#endif
