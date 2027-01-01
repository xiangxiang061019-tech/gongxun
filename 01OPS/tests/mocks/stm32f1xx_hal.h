#ifndef OPS_TEST_HAL_H
#define OPS_TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

/* Only the peripherals touched by the production driver. No protocol,
 * filter, kinematics, persistence or DMA queue logic is mocked here. */
typedef struct { uint32_t SR, DR, BRR, CR1, CR2, CR3; } USART_TypeDef;
typedef struct { uint32_t CCR, CNDTR, CPAR, CMAR; } DMA_Channel_TypeDef;
typedef struct { uint32_t ISR, IFCR; } DMA_TypeDef;
typedef struct { uint32_t CNT, running; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint32_t IDR; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Pull, Mode, Speed; } GPIO_InitTypeDef;
typedef struct { uint32_t PR; } EXTI_TypeDef;
typedef struct { uint32_t TypeErase, PageAddress, NbPages; } FLASH_EraseInitTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
extern USART_TypeDef uart_reg[2];
extern DMA_Channel_TypeDef channels[8];
extern DMA_TypeDef channel_flags;
extern GPIO_TypeDef ports[3];
extern TIM_TypeDef timers[2];
extern EXTI_TypeDef exti_reg;
extern uint32_t clock_ms, primask, basepri;
#define DMA1 (&channel_flags)
#define DMA1_Channel4 (channels + 4)
#define DMA1_Channel5 (channels + 5)
#define DMA1_Channel6 (channels + 6)
#define DMA1_Channel7 (channels + 7)
#define USART1 (&uart_reg[0])
#define USART2 (&uart_reg[1])
#define TIM1 (&timers[0])
#define TIM2 (&timers[1])
#define GPIOA (&ports[0])
#define GPIOB (&ports[1])
#define GPIOC (&ports[2])
#define EXTI (&exti_reg)
#define GPIO_PIN_0 1U
#define GPIO_PIN_2 4U
#define GPIO_PIN_3 8U
#define GPIO_PIN_5 32U
#define GPIO_PIN_6 64U
#define GPIO_PIN_7 128U
#define GPIO_PIN_8 256U
#define GPIO_PIN_10 1024U
#define GPIO_PIN_11 2048U
#define GPIO_PIN_13 8192U
#define GPIO_PIN_14 16384U
#define GPIO_PIN_15 32768U
#define GPIO_MODE_AF_PP 2U
#define GPIO_MODE_INPUT 0U
#define GPIO_PULLUP 1U
#define GPIO_SPEED_FREQ_HIGH 3U
#define USART1_IRQn 37U
#define USART2_IRQn 38U
#define USART_SR_PE 1U
#define USART_SR_FE 2U
#define USART_SR_NE 4U
#define USART_SR_ORE 8U
#define USART_CR1_RE 4U
#define USART_CR1_TE 8U
#define USART_CR1_UE 8192U
#define USART_CR3_EIE 1U
#define USART_CR3_DMAR 64U
#define USART_CR3_DMAT 128U
#define DMA_CCR_EN 1U
#define DMA_CCR_TCIE 2U
#define DMA_CCR_TEIE 8U
#define DMA_CCR_DIR 16U
#define DMA_CCR_CIRC 32U
#define DMA_CCR_MINC 128U
#define DMA_CCR_PL_1 8192U
#define DMA_ISR_TCIF4 (1U << 13)
#define DMA_ISR_TCIF5 (1U << 17)
#define DMA_ISR_TCIF6 (1U << 21)
#define DMA_ISR_TCIF7 (1U << 25)
#define FLASH_PAGE_SIZE 1024U
#define FLASH_TYPEERASE_PAGES 0U
#define FLASH_TYPEPROGRAM_HALFWORD 1U
#define FLASH_FLAG_EOP 0x20U
#define FLASH_FLAG_PGERR 0x04U
#define FLASH_FLAG_WRPERR 0x10U
void host_flash_clear(uint32_t flags);
#define __HAL_FLASH_CLEAR_FLAG(bits) host_flash_clear(bits)
#define __NVIC_PRIO_BITS 4U
#define __DMB() ((void)0)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#define __HAL_RCC_USART1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_USART2_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_AFIO_REMAP_USART1_ENABLE() ((void)0)
#define __HAL_AFIO_REMAP_SWJ_NOJTAG() ((void)0)
#define __get_PRIMASK() primask
#define __disable_irq() (primask = 1U)
#define __set_PRIMASK(v) (primask = (v))
#define __get_BASEPRI() basepri
static inline void __set_BASEPRI_MAX(uint32_t p)
{
    if (!basepri || basepri > p) basepri = p;
}
void clear_dma_flags(void);
static inline void __set_BASEPRI(uint32_t p) { clear_dma_flags(); basepri = p; }
static inline void HAL_NVIC_SetPriority(uint32_t n, uint32_t p, uint32_t s)
{ (void)n; (void)p; (void)s; }
static inline void HAL_NVIC_EnableIRQ(uint32_t n) { (void)n; }
static inline void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *cfg)
{ (void)port; (void)cfg; }
static inline HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *t)
{ t->Instance->running = 1U; return HAL_OK; }
static inline uint32_t HAL_GetTick(void) { return clock_ms; }
static inline void HAL_IncTick(void) { ++clock_ms; }
uint8_t *host_flash_page(uint32_t address);
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *, uint32_t *err);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t addr, uint64_t data);
#endif
