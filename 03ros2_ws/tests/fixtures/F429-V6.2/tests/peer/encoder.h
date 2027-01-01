#ifndef OPS_ENCODER_H
#define OPS_ENCODER_H
#include <stdint.h>

typedef struct {
    int32_t count[2];
    uint8_t quiet;
} wheel_sample_t;

void Encoder_init(void);
void Encoder_reset_accum(void);
void Encoder_dir_edge(uint8_t wheel, uint16_t counter, uint8_t high);
void Encoder_sample(wheel_sample_t *out);
uint8_t Encoder_idle(void);
#endif
