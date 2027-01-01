#ifndef TEST_MAIN_H
#define TEST_MAIN_H
#include <stdint.h>
#define __DMB() ((void)0)
#define __DSB() ((void)0)
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t remaining; } DMA_HandleTypeDef;
typedef struct { uint32_t BRR; } test_uart_regs_t;
typedef struct {
    test_uart_regs_t *Instance;
    DMA_HandleTypeDef *hdmarx;
    struct { uint32_t BaudRate; } Init;
} UART_HandleTypeDef;
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->remaining)
typedef struct { uint32_t IDR; } test_gpio_t;
extern test_gpio_t test_gpio_a;
#define GPIOA (&test_gpio_a)
#define GPIOD (&test_gpio_a)
void Error_Handler(void);
#define GPIO_PIN_0 (1U << 0)
#define GPIO_PIN_1 (1U << 1)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_PIN_10 (1U << 10)
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);
void __set_PRIMASK(uint32_t value);
#define __HAL_UART_CLEAR_OREFLAG(uart) ((void)(uart))
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef*, uint8_t*, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef*);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef*);
HAL_StatusTypeDef HAL_UART_AbortReceive_IT(UART_HandleTypeDef*);
HAL_StatusTypeDef HAL_UART_AbortTransmit_IT(UART_HandleTypeDef*);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef*, const uint8_t*, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*, uint8_t*, uint16_t, uint32_t);

#ifdef TEST_BUS_DMA
extern struct test_core_debug { uint32_t DEMCR; } test_core_debug;
extern struct test_dwt { uint32_t CTRL, CYCCNT; } test_dwt;
extern uint32_t SystemCoreClock;
#define CoreDebug (&test_core_debug)
#define DWT (&test_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define __HAL_UART_DISABLE(uart) ((void)(uart))
#define __HAL_UART_ENABLE(uart) ((void)(uart))
#define UART_BRR_SAMPLING16(pclk, baud) ((pclk) / (baud))
static inline uint32_t HAL_RCC_GetPCLK2Freq(void) { return 90000000U; }
static inline uint32_t __get_IPSR(void) { return 0U; }
#endif
#endif
