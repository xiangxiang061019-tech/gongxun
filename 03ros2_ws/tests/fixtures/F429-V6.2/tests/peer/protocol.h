#ifndef OPS_PROTOCOL_H
#define OPS_PROTOCOL_H
#include <stdint.h>

enum { OPS_POSE = 0x01, OPS_ACK = 0x02, OPS_CMD = 0x10 };
enum { ZERO_ORIGIN = 1, SET_POSE, SET_CAL_SAVE, IMU_BIAS_CAL, GET_CAL };
enum { OPS_OK, BAD_PARAM, BUSY, NOT_READY, FLASH_FAIL, MOVING };
enum {
    POSE_VALID = 1U, ZUPT_LOCKED = 2U, DEGRADED = 4U, GYRO_VALID = 8U,
    IMU_VALID = 16U, CAL_LOADED_FLASH = 32U, IMUCAL_BUSY = 64U, ENCODER_QUIET = 128U
};
enum { OPS_CMD_BYTES = 38, OPS_POSE_BYTES = 38, OPS_ACK_BYTES = 42 };

typedef struct {
    float scale[2], alpha[2], lx, ly;
} ops9_cal_t;
typedef struct {
    int32_t x_cmm, y_cmm, yaw_mdeg;
} ops_position_t;
typedef struct {
    uint32_t tick_ms;
    uint16_t epoch_id, flags;
    ops_position_t position;
    int16_t gz_cdps, b53_mdps, b52_mdps;
    uint16_t imu_age_ms;
} ops_pose_t;
typedef struct {
    uint16_t req_seq;
    uint8_t cmd, status;
    uint16_t epoch_id, flags;
    ops9_cal_t cal;
} ops_ack_t;
typedef struct {
    uint8_t cmd, subflags;
    uint16_t reserved;
    uint8_t arg[24];
} ops_cmd_t;
typedef struct {
    uint16_t seq;
    ops_cmd_t data;
} ops_request_t;
typedef struct {
    uint8_t frame[OPS_CMD_BYTES], used;
    uint32_t crc_errors;
} ops_parser_t;

uint16_t Ops_crc16(const void *data, uint32_t length);
/* Type fixes the length. Payload is copied to/from an aligned native object. */
uint8_t Ops_pack(uint8_t *out, uint8_t type, uint16_t seq, const void *payload);
uint8_t Ops_feed(ops_parser_t *parser, uint8_t byte, ops_request_t *request);
#endif
