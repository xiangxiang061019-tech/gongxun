#include "encoder.h"
#include "tim.h"

typedef struct {
    uint16_t counter;
    int8_t sign;
    int32_t signed_sum;
} edge_accumulator_t;

static volatile edge_accumulator_t edges[2];
static volatile uint8_t activity;
static uint16_t observed[2];

/* Only these very short counter snapshots serialize with priority 0.
 * In particular no serial copy, parser or estimator runs under PRIMASK. */
void Encoder_init(void)
{
    uint32_t mask = __get_PRIMASK();
    uint16_t levels;
    if (HAL_TIM_Base_Start(&htim1) != HAL_OK || HAL_TIM_Base_Start(&htim2) != HAL_OK)
        Error_Handler();
    __disable_irq();
    levels = (uint16_t)GPIOA->IDR;
    edges[0].sign = (levels & DIRT1_Pin) ? 1 : -1;
    edges[1].sign = (levels & DIRT1A11_Pin) ? 1 : -1;
    observed[0] = edges[0].counter = (uint16_t)TIM1->CNT;
    observed[1] = edges[1].counter = (uint16_t)TIM2->CNT;
    edges[0].signed_sum = edges[1].signed_sum = 0;
    activity = 0U;
    __set_PRIMASK(mask);
}

/* Preserve evidence of real motion across a command. Only the integration
 * baseline changes. The separate stillness baseline is not moved here. */
void Encoder_reset_accum(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    edges[0].counter = (uint16_t)TIM1->CNT;
    edges[1].counter = (uint16_t)TIM2->CNT;
    edges[0].signed_sum = edges[1].signed_sum = 0;
    __set_PRIMASK(mask);
}

static void account(uint8_t i, uint16_t counter)
{
    uint16_t steps = (uint16_t)(counter - edges[i].counter);
    edges[i].counter = counter;
    edges[i].signed_sum += (int32_t)steps * edges[i].sign;
}

void Encoder_dir_edge(uint8_t wheel, uint16_t counter, uint8_t high)
{
    account(wheel, counter);
    edges[wheel].sign = high ? 1 : -1;
    activity = 1U;
}

uint8_t Encoder_idle(void)
{
    return (uint8_t)((uint16_t)TIM1->CNT == observed[0] &&
        (uint16_t)TIM2->CNT == observed[1] && !activity &&
        !(EXTI->PR & (DIRT1_Pin | DIRT1A11_Pin)));
}

void Encoder_sample(wheel_sample_t *out)
{
    uint32_t mask = __get_PRIMASK();
    uint16_t a, b;
    __disable_irq();
    a = (uint16_t)TIM1->CNT;
    b = (uint16_t)TIM2->CNT;
    out->quiet = (uint8_t)(!activity && observed[0] == a && observed[1] == b &&
                            !(EXTI->PR & (DIRT1_Pin | DIRT1A11_Pin)));
    observed[0] = a;
    observed[1] = b;
    account(0, a);
    account(1, b);
    out->count[0] = edges[0].signed_sum;
    out->count[1] = edges[1].signed_sum;
    edges[0].signed_sum = edges[1].signed_sum = 0;
    activity = 0U;
    __set_PRIMASK(mask);
}
