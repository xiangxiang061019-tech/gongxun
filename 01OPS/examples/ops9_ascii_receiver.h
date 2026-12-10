#ifndef OPS9_ASCII_RECEIVER_H
#define OPS9_ASCII_RECEIVER_H
#include <stdint.h>

typedef struct
{
    float x_mm;
    float y_mm;
    float yaw_deg; /* Continuous angle, not restricted to +/-180 degrees. */
    uint32_t sequence;
    uint8_t has_sequence;
} ops9_ascii_pose_t;

typedef struct
{
    char line[96];
    uint16_t used;
    uint32_t received_frames;
    uint32_t bad_frames;
    uint32_t missing_frames;
    uint32_t duplicate_frames;
    uint32_t sequence_resets;
    uint32_t last_sequence;
    uint8_t sequence_valid;
} ops9_ascii_receiver_t;

void ops9_ascii_receiver_init(ops9_ascii_receiver_t *receiver);
/* Feed every received byte in order, regardless of UART/DMA chunk boundaries.
 * Numeric fields require exactly 1 or 3 decimals and no leading plus sign.
 * Their unsigned scaled magnitude must be <=2147483647 (scale 10 or 1000).
 * Returns 1 for a complete CRC-valid pose, 0 while waiting, -1 for a bad frame.
 * Output is only changed when a frame passes all checks. Single caller only. */
int ops9_ascii_receive_byte(ops9_ascii_receiver_t *receiver, uint8_t byte,
                           ops9_ascii_pose_t *output);
#endif
