/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32f1xx_it.h"
#include "encoder.h"
#include "usart.h"

void SysTick_Handler(void) { HAL_IncTick(); }
void USART1_IRQHandler(void) { Serial_error_irq(SENSOR); }
void USART2_IRQHandler(void) { Serial_error_irq(LINK); }
void DMA1_Channel4_IRQHandler(void) { Serial_tx_irq(SENSOR); }
void DMA1_Channel5_IRQHandler(void) { Serial_rx_irq(SENSOR); }
void DMA1_Channel6_IRQHandler(void) { Serial_rx_irq(LINK); }
void DMA1_Channel7_IRQHandler(void) { Serial_tx_irq(LINK); }

/* Capture both clocks before servicing either edge. No FP in this IRQ. */
void EXTI15_10_IRQHandler(void)
{
  uint32_t lines = EXTI->PR & (DIRT1_Pin | DIRT1A11_Pin);
  uint16_t count0, count1, levels;
  EXTI->PR = lines; /* Leave any subsequent edge pending for re-entry. */
  count0 = (uint16_t)TIM1->CNT;
  count1 = (uint16_t)TIM2->CNT;
  levels = (uint16_t)GPIOA->IDR;
  if ((lines & DIRT1_Pin) != 0U)
    Encoder_dir_edge(0U, count0, (uint8_t)((levels & DIRT1_Pin) != 0U));
  if ((lines & DIRT1A11_Pin) != 0U)
    Encoder_dir_edge(1U, count1, (uint8_t)((levels & DIRT1A11_Pin) != 0U));
}

