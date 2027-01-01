#ifndef MOTOR_BUS_FRAMES_H
#define MOTOR_BUS_FRAMES_H

#include <stdint.h>

/* ZDT X42S, X firmware, TTL/RS485 with fixed 0x6B checksum. */
enum {
    X42S_FRAME_END            = 0x6B,
    X42S_READ_PHASE_CURRENT    = 0x27,
    X42S_READ_RPM             = 0x35,
    X42S_READ_POSITION        = 0x36,
    X42S_READ_STATUS          = 0x3A,
    X42S_READ_HOMING_STATUS   = 0x3B,
    X42S_SET_MODE             = 0x46,
    X42S_SET_PID              = 0x4A,
    X42S_SET_STIFFNESS        = 0x4B,
    X42S_SET_HOMING_PARAMS    = 0x4C,
    X42S_START_HOMING         = 0x9A,
    X42S_ABORT_HOMING         = 0x9C,
    X42S_ENABLE               = 0xF3,
    X42S_VELOCITY_CLIM        = 0xC6,
    X42S_VELOCITY             = 0xF6,
    X42S_TRAJECTORY_POSITION  = 0xFD,
    X42S_STOP                 = 0xFE,
    X42S_SYNC                 = 0xFF,
    X42S_EXECUTE_NOW          = 0,
    X42S_PRELOAD              = 1,
    X42S_FROM_ACTUAL_POSITION = 2,
    X42S_STOP_SIZE            = 5,
    X42S_VELOCITY_SIZE        = 9,
    X42S_VELOCITY_CLIM_SIZE   = 11,
    X42S_POSITION_SIZE        = 16,
    X42S_HOMING_PARAMS_SIZE   = 20,
    X42S_PID_SIZE             = 21,
    X42S_STIFFNESS_SIZE       = 9,
    X42S_START_HOMING_SIZE    = 5,
    X42S_ABORT_HOMING_SIZE    = 4,
    X42S_SYNC_SIZE            = 4,
    X42S_POSITION_REPLY_SIZE  = 8
};

static inline void motor_bus_put_u16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value >> 8U);
    out[1] = (uint8_t)value;
}

static inline void motor_bus_put_u32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value >> 24U);
    out[1] = (uint8_t)(value >> 16U);
    out[2] = (uint8_t)(value >> 8U);
    out[3] = (uint8_t)value;
}

static inline void motor_bus_velocity_frame(uint8_t frame[X42S_VELOCITY_SIZE],
                                            uint8_t address, uint8_t direction, uint16_t speed_x10,
                                            uint16_t ramp, uint8_t sync)
{
    frame[0] = address;
    frame[1] = X42S_VELOCITY;
    frame[2] = direction;
    motor_bus_put_u16(&frame[3], ramp);
    motor_bus_put_u16(&frame[5], speed_x10);
    frame[7] = sync;
    frame[8] = X42S_FRAME_END;
}

/* Official ZDT_X42S V1.0.5 5.3.6 (X firmware): speed mode with phase current limit (0xC6). */
static inline void motor_bus_velocity_clim_frame(uint8_t frame[X42S_VELOCITY_CLIM_SIZE],
                                                 uint8_t address, uint8_t direction,
                                                 uint16_t speed_x10, uint16_t ramp,
                                                 uint16_t max_ma, uint8_t sync)
{
    frame[0] = address;
    frame[1] = X42S_VELOCITY_CLIM;
    frame[2] = direction;
    motor_bus_put_u16(&frame[3], ramp);
    motor_bus_put_u16(&frame[5], speed_x10);
    frame[7] = sync;
    motor_bus_put_u16(&frame[8], max_ma);
    frame[10] = X42S_FRAME_END;
}

static inline void motor_bus_position_frame(uint8_t frame[X42S_POSITION_SIZE],
                                            uint8_t address, int32_t angle_tenths, uint16_t speed_x10,
                                            uint16_t accel, uint16_t decel,
                                            uint8_t reference, uint8_t sync)
{
    uint8_t reverse = angle_tenths < 0;
    uint32_t magnitude = (uint32_t)(reverse ? -(int64_t)angle_tenths : angle_tenths);
    frame[0] = address;
    frame[1] = X42S_TRAJECTORY_POSITION;
    frame[2] = reverse;
    motor_bus_put_u16(&frame[3], accel);
    motor_bus_put_u16(&frame[5], decel);
    motor_bus_put_u16(&frame[7], speed_x10);
    motor_bus_put_u16(&frame[9], (uint16_t)(magnitude >> 16U));
    motor_bus_put_u16(&frame[11], (uint16_t)magnitude);
    frame[13] = reference;
    frame[14] = sync;
    frame[15] = X42S_FRAME_END;
}

static inline void motor_bus_stop_frame(uint8_t frame[X42S_STOP_SIZE], uint8_t address, uint8_t sync)
{
    frame[0] = address;
    frame[1] = X42S_STOP;
    frame[2] = 0x98U;
    frame[3] = sync;
    frame[4] = X42S_FRAME_END;
}

static inline void motor_bus_homing_params_frame(uint8_t frame[X42S_HOMING_PARAMS_SIZE],
                                                 uint8_t address, uint8_t save,
                                                 uint8_t mode, uint8_t dir,
                                                 uint16_t vel_rpm, uint32_t timeout_ms,
                                                 uint16_t stall_vel_rpm, uint16_t stall_ma,
                                                 uint16_t stall_ms, uint8_t power_on_home)
{
    frame[0] = address;
    frame[1] = X42S_SET_HOMING_PARAMS;
    frame[2] = 0xAEU;
    frame[3] = save ? 1U : 0U;
    frame[4] = mode;
    frame[5] = dir ? 1U : 0U;
    motor_bus_put_u16(&frame[6], vel_rpm);
    motor_bus_put_u32(&frame[8], timeout_ms);
    motor_bus_put_u16(&frame[12], stall_vel_rpm);
    motor_bus_put_u16(&frame[14], stall_ma);
    motor_bus_put_u16(&frame[16], stall_ms);
    frame[18] = power_on_home ? 1U : 0U;
    frame[19] = X42S_FRAME_END;
}

static inline void motor_bus_start_homing_frame(uint8_t frame[X42S_START_HOMING_SIZE],
                                                uint8_t address, uint8_t mode, uint8_t sync)
{
    frame[0] = address;
    frame[1] = X42S_START_HOMING;
    frame[2] = mode;
    frame[3] = sync ? 1U : 0U;
    frame[4] = X42S_FRAME_END;
}

static inline void motor_bus_abort_homing_frame(uint8_t frame[X42S_ABORT_HOMING_SIZE],
                                                uint8_t address)
{
    frame[0] = address;
    frame[1] = X42S_ABORT_HOMING;
    frame[2] = 0x48U;
    frame[3] = X42S_FRAME_END;
}

/* Official ZDT_X42S V1.0.5 5.6.15 (X firmware): modify PID (0x4A C3). */
static inline void motor_bus_pid_frame(uint8_t frame[X42S_PID_SIZE],
                                       uint8_t address, uint8_t save,
                                       uint32_t ptkp, uint32_t pbkp,
                                       uint32_t vkp, uint32_t vki)
{
    frame[0] = address;
    frame[1] = X42S_SET_PID;
    frame[2] = 0xC3U;
    frame[3] = save ? 1U : 0U;
    motor_bus_put_u32(&frame[4], ptkp);
    motor_bus_put_u32(&frame[8], pbkp);
    motor_bus_put_u32(&frame[12], vkp);
    motor_bus_put_u32(&frame[16], vki);
    frame[20] = X42S_FRAME_END;
}

/* Official ZDT_X42S V1.0.5 5.6.27 (X42S/Y42): modify stiffness (0x4B 57). */
static inline void motor_bus_stiffness_frame(uint8_t frame[X42S_STIFFNESS_SIZE],
                                             uint8_t address, uint8_t save,
                                             uint32_t stiffness)
{
    frame[0] = address;
    frame[1] = X42S_SET_STIFFNESS;
    frame[2] = 0x57U;
    frame[3] = save ? 1U : 0U;
    motor_bus_put_u32(&frame[4], stiffness);
    frame[8] = X42S_FRAME_END;
}

/* 0x36 is a sign byte followed by a big-endian magnitude in tenths of a degree. */
static inline uint8_t motor_bus_decode_position(const uint8_t frame[X42S_POSITION_REPLY_SIZE],
                                               int32_t *angle_tenths)
{
    uint32_t magnitude;
    int64_t angle;
    if (frame[1] != X42S_READ_POSITION || frame[2] > 1U || frame[7] != X42S_FRAME_END)
        return 0U;
    magnitude = ((uint32_t)frame[3] << 24U) | ((uint32_t)frame[4] << 16U) |
                ((uint32_t)frame[5] << 8U) | frame[6];
    angle = frame[2] ? -(int64_t)magnitude : (int64_t)magnitude;
    if (angle < INT32_MIN || angle > INT32_MAX)
        return 0U;
    *angle_tenths = (int32_t)angle;
    return 1U;
}

/* Total reply length including address and fixed checksum. */
static inline uint8_t motor_bus_reply_length(uint8_t command)
{
    switch (command) {
    case X42S_READ_POSITION: return X42S_POSITION_REPLY_SIZE;
    case X42S_READ_PHASE_CURRENT: return 5U;
    case X42S_READ_RPM: return 6U;
    case 0x42U: return 37U;
    case 0x1FU: return 7U;
    case X42S_READ_STATUS: case X42S_READ_HOMING_STATUS:
    case X42S_TRAJECTORY_POSITION: case X42S_VELOCITY: case X42S_VELOCITY_CLIM:
    case X42S_SET_MODE: case X42S_SET_PID: case X42S_SET_STIFFNESS:
    case X42S_SET_HOMING_PARAMS: case X42S_ENABLE: case X42S_STOP: case X42S_SYNC:
    case 0x0AU: case 0x0EU: case X42S_START_HOMING: case X42S_ABORT_HOMING: case 0x84U: case 0xAEU:
    case 0x4FU: case 0xD5U: case 0x00U:
        return 4U;
    default:
        return 0U;
    }
}

#endif
