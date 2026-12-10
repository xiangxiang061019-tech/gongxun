#ifndef _ENCODER_H
#define _ENCODER_H
#include "stm32f1xx_hal.h"
#include "app_config.h"
#ifndef PI
#define PI OPS9_PI
#endif

typedef struct
{
    float rate;
    int8_t dirt;
    int32_t count;
    int64_t total_count;
} encoder_para_t;

typedef struct
{
    uint32_t start_ms;
    uint32_t end_ms;
    int32_t count[2];
} encoder_sample_t;

/* Returns the timestamp of the counter baseline, even in IMU-only mode. */
uint32_t Encoder_init(void);
void Encoder_stop(void);
/* Samples both wheels once per new HAL tick; 0 means no interval captured. */
uint8_t Encoder_task(encoder_sample_t *sample);
const encoder_para_t *get_encoder_para_point(uint8_t num);
#endif
