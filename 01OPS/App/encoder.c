#include "encoder.h"
#include "tim.h"
#include "main.h"
#include <string.h>

static encoder_para_t encoder_para[2];
#if OPS9_ENCODER_ENABLED
static uint16_t last_counter[2];
static uint32_t last_sample_ms;
#endif

uint32_t Encoder_init(void)
{
#if OPS9_ENCODER_ENABLED
    uint32_t irq_state;
#endif
    memset(encoder_para, 0, sizeof(encoder_para));
#if OPS9_ENCODER_ENABLED
    /* TIM1/TIM2 already use external clock mode 1: STEP plus GPIO direction. */
    if (HAL_TIM_Base_Start(&htim1) != HAL_OK || HAL_TIM_Base_Start(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
    irq_state = __get_PRIMASK();
    __disable_irq();
    last_sample_ms = HAL_GetTick();
    last_counter[0] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    last_counter[1] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    __set_PRIMASK(irq_state);
    return last_sample_ms;
#else
    return HAL_GetTick();
#endif
}

uint8_t Encoder_task(encoder_sample_t *sample)
{
#if OPS9_ENCODER_ENABLED
    uint16_t counters[2];
    GPIO_PinState pins[2];
    uint32_t irq_state = __get_PRIMASK();
    uint32_t elapsed_ms;
    uint8_t i;
    __disable_irq();
    sample->end_ms = HAL_GetTick();
    elapsed_ms = (uint32_t)(sample->end_ms - last_sample_ms);
    if (elapsed_ms == 0U)
    {
        __set_PRIMASK(irq_state);
        return 0U;
    }
    /* Timestamp the counter read, not the beginning of the main loop. */
    counters[0] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    counters[1] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    pins[0] = HAL_GPIO_ReadPin(GPIOA, DIRT1_Pin);
    pins[1] = HAL_GPIO_ReadPin(GPIOA, DIRT1A11_Pin);
    __set_PRIMASK(irq_state);
    sample->start_ms = last_sample_ms;
    last_sample_ms = sample->end_ms;
    for (i = 0U; i < 2U; ++i)
    {
        uint16_t delta = (uint16_t)(counters[i] - last_counter[i]);
        int8_t direction = pins[i] == GPIO_PIN_SET ? 1 : -1;
        last_counter[i] = counters[i];
        /* A DIR reversal inside an interval cannot be reconstructed from STEP. */
        sample->count[i] = (int32_t)delta * direction;
        encoder_para[i].dirt = direction;
        encoder_para[i].count = sample->count[i];
        encoder_para[i].total_count += sample->count[i];
        encoder_para[i].rate = (float)sample->count[i] *
            (2.0f * OPS9_PI / OPS9_ENCODER_PULSES) * (1000.0f / (float)elapsed_ms);
    }
    return 1U;
#else
    (void)sample;
    return 0U;
#endif
}

const encoder_para_t *get_encoder_para_point(uint8_t num)
{
    return num < 2U ? &encoder_para[num] : NULL;
}

void Encoder_stop(void)
{
#if OPS9_ENCODER_ENABLED
    if (HAL_TIM_Base_Stop(&htim1) != HAL_OK || HAL_TIM_Base_Stop(&htim2) != HAL_OK) Error_Handler();
#endif
}
