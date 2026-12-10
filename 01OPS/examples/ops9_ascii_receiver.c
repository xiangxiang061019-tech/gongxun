#include "ops9_ascii_receiver.h"
#include <stddef.h>
#include <string.h>

static int ascii_rx_digit(char value)
{
    return value >= '0' && value <= '9';
}

static int ascii_rx_number(const char **cursor, float *output)
{
    const char *p = *cursor;
    uint32_t scaled = 0U;
    unsigned decimals;
    int negative = 0;
    if (*p == '-') { negative = 1; ++p; }
    if (!ascii_rx_digit(*p)) return 0;
    while (ascii_rx_digit(*p))
    {
        uint32_t digit = (uint32_t)(*p - '0');
        if (scaled > (2147483647U - digit) / 10U) return 0;
        scaled = scaled * 10U + digit;
        ++p;
    }
    if (*p++ != '.') return 0;
    decimals = 0U;
    while (ascii_rx_digit(*p))
    {
        uint32_t digit;
        if (decimals == 3U) return 0;
        digit = (uint32_t)(*p - '0');
        if (scaled > (2147483647U - digit) / 10U) return 0;
        scaled = scaled * 10U + digit;
        ++p;
        ++decimals;
    }
    if (decimals != 1U && decimals != 3U) return 0;
    /* Divide before the final float conversion to avoid reciprocal bias. */
    *output = (float)((negative ? -(double)scaled : (double)scaled) /
        (decimals == 1U ? 10.0 : 1000.0));
    *cursor = p;
    return 1;
}

static uint8_t ascii_rx_crc8(const char *data, size_t length)
{
    uint8_t crc = 0xFFU;
    size_t i;
    unsigned bit;
    for (i = 0U; i < length; ++i)
    {
        crc ^= (uint8_t)data[i];
        for (bit = 0U; bit < 8U; ++bit)
            crc = (uint8_t)((crc >> 1U) ^ ((crc & 1U) ? 0x8CU : 0U));
    }
    return crc;
}

static int ascii_rx_parse(const char *line, ops9_ascii_pose_t *output)
{
    ops9_ascii_pose_t candidate = {0};
    const char *p = line;
    const char *checksum_start;
    uint32_t checksum = 0U;
    unsigned i;
    if (strncmp(p, "X=", 2U) != 0) return 0;
    p += 2;
    if (!ascii_rx_number(&p, &candidate.x_mm)) return 0;
    if (strncmp(p, ",Y=", 3U) != 0) return 0;
    p += 3;
    if (!ascii_rx_number(&p, &candidate.y_mm)) return 0;
    if (strncmp(p, ",A=", 3U) != 0) return 0;
    p += 3;
    if (!ascii_rx_number(&p, &candidate.yaw_deg)) return 0;
    if (strncmp(p, ",N=", 3U) == 0)
    {
        p += 3;
        if (!ascii_rx_digit(*p)) return 0;
        while (ascii_rx_digit(*p))
        {
            uint32_t digit = (uint32_t)(*p++ - '0');
            if (candidate.sequence > (UINT32_MAX - digit) / 10U) return 0;
            candidate.sequence = candidate.sequence * 10U + digit;
        }
        candidate.has_sequence = 1U;
    }
    checksum_start = p;
    if (strncmp(p, ",C=", 3U) != 0) return 0;
    p += 3;
    for (i = 0U; i < 3U; ++i)
    {
        if (!ascii_rx_digit(*p)) return 0;
        checksum = checksum * 10U + (uint32_t)(*p++ - '0');
    }
    if (strcmp(p, "\r\n") != 0 || checksum > 255U) return 0;
    if (ascii_rx_crc8(line, (size_t)(checksum_start - line)) != (uint8_t)checksum) return 0;
    *output = candidate;
    return 1;
}

void ops9_ascii_receiver_init(ops9_ascii_receiver_t *receiver)
{
    if (receiver != NULL) memset(receiver, 0, sizeof(*receiver));
}

int ops9_ascii_receive_byte(ops9_ascii_receiver_t *receiver, uint8_t byte,
                           ops9_ascii_pose_t *output)
{
    int valid;
    if (receiver == NULL || output == NULL) return -1;
    /* X cannot occur inside the numeric payload: restart on every frame head. */
    if (byte == 'X')
    {
        receiver->line[0] = 'X';
        receiver->used = 1U;
        return 0;
    }
    if (receiver->used == 0U) return 0;
    if (receiver->used == 1U && byte != '=') { receiver->used = 0U; return 0; }
    if (byte == 0U || receiver->used >= sizeof(receiver->line) - 1U)
    {
        receiver->used = 0U;
        receiver->bad_frames++;
        return -1;
    }
    receiver->line[receiver->used++] = (char)byte;
    if (byte != '\n') return 0;
    receiver->line[receiver->used] = '\0';
    valid = ascii_rx_parse(receiver->line, output);
    receiver->used = 0U;
    if (!valid) { receiver->bad_frames++; return -1; }
    receiver->received_frames++;
    if (output->has_sequence != 0U)
    {
        if (receiver->sequence_valid != 0U)
        {
            uint32_t delta = output->sequence - receiver->last_sequence;
            if (delta == 0U) receiver->duplicate_frames++;
            else if (delta < 0x80000000U) receiver->missing_frames += delta - 1U;
            else receiver->sequence_resets++;
        }
        receiver->last_sequence = output->sequence;
        receiver->sequence_valid = 1U;
    }
    return 1;
}
