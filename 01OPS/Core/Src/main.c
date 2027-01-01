/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "ops9_session.h"

static void SystemClock_Config(void);
volatile uint32_t task_overrun_count;

/* Start independent LSI watchdog early. 64 * 1250 LSI cycles, nominal 2 s.
 * The only periodic reload is after a full foreground pass, never an ISR. */
static void watchdog_start(void)
{
  IWDG->KR = 0xCCCCU;
  IWDG->KR = 0x5555U;
  IWDG->PR = IWDG_PR_PR_2;
  IWDG->RLR = 1249U;
  while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) { }
  IWDG->KR = 0xAAAAU;
  IWDG->KR = 0U;
}

int main(void)
{
    uint32_t last, led;
    HAL_Init();
    watchdog_start();
    SystemClock_Config();
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
    HAL_NVIC_SetPriority(SysTick_IRQn, 1, 0);
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_GPIO_Init(); /* Enables EXTI15_10, whose handler reads both counters. */
    MX_DMA_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    Ops9_init();
    led = last = HAL_GetTick();
    for (;;)
    {
        uint32_t now = HAL_GetTick();
        if (now == last) continue;
        if (now - last > 1U) ++task_overrun_count;
        last = now;
        Ops9_tick(now);
        if (now - led >= 1000U)
        {
            led = now;
            HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
        }
        IWDG->KR = 0xAAAAU;
    }
}

static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  MODIFY_REG(RCC->CFGR, RCC_CFGR_ADCPRE, RCC_CFGR_ADCPRE_DIV6);
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) { /* IWDG is fed only after successful foreground work. */ }
}
