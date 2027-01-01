/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "cmsis_os.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "rk/rk_link.h"
#include "rk/rk_tx.h"
#include "servo/servo_bus.h"
#include "motor_bus/motor_bus_x42s.h"
#include "system/fault_capture.h"
#include "config/config_app.h"
#include "ops/ops_link.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_UART4_UART_Init();
  MX_USART6_UART_Init();
  /* 未使用外设已裁剪（保留 USART1/2/3/6 + GPIO + DMA） */
  /* USER CODE BEGIN 2 */

  rk_link_init();
  ops_link_init();

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* The scheduler should never return. */
  fault_capture(0x101U);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 15;
  RCC_OscInitStruct.PLL.PLLN = 216;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


#include "system/uart_recover.h"
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  const uint8_t tx_dma = uart_dma_tx_error(huart->ErrorCode & HAL_UART_ERROR_DMA,
      huart->hdmatx ? huart->hdmatx->ErrorCode : 0U);
  if (huart->Instance == UART4)
  {
    rk_link_uart_error();
    if (tx_dma)
      rk_tx_uart_error();
  }
  else if (huart->Instance == USART1)
  {
    rk_link_debug_uart_error();
    if (tx_dma)
      rk_tx_debug_uart_error();
  }
  else if (huart->Instance == USART2)
  {
    ops_link_uart_error();
    if (tx_dma) ops_link_tx_aborted();
  }
  else if (huart->Instance == USART3)
  {
    const uint32_t err = huart->ErrorCode;
    if (tx_dma)
      motor_bus_x42s_uart_error();
    if (err & HAL_UART_ERROR_DMA)
      motor_bus_x42s_uart_rx_error();
    else
      motor_bus_x42s_uart_rx_glitch();
  }
#if SERVO_ENABLE
  else if (huart->Instance == USART6) {
    if (tx_dma) servo_tx_error();
    servo_rx_error();
  }
#endif
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
    motor_bus_x42s_uart_tx_complete();
  else if (huart->Instance == UART4)
    rk_tx_uart_complete();
  else if (huart->Instance == USART1)
    rk_tx_debug_uart_complete();
  else if (huart->Instance == USART2)
    ops_link_tx_complete();
#if SERVO_ENABLE
  else if (huart->Instance == USART6)
    servo_tx_complete();
#endif
}

void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) motor_bus_x42s_uart_tx_aborted();
  else if (huart->Instance == UART4) rk_tx_uart_aborted(RK_LINK_SOURCE_PRIMARY);
  else if (huart->Instance == USART1) rk_tx_uart_aborted(RK_LINK_SOURCE_DEBUG);
  else if (huart->Instance == USART2) ops_link_tx_aborted();
#if SERVO_ENABLE
  else if (huart->Instance == USART6) servo_tx_aborted();
#endif
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3) motor_bus_x42s_uart_rx_aborted();
  else if (huart->Instance == UART4) rk_link_rx_aborted(RK_LINK_SOURCE_PRIMARY);
  else if (huart->Instance == USART1) rk_link_rx_aborted(RK_LINK_SOURCE_DEBUG);
  else if (huart->Instance == USART2) ops_link_rx_aborted();
#if SERVO_ENABLE
  else if (huart->Instance == USART6) servo_rx_aborted();
#endif
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  if (huart->Instance == UART4)
    rk_link_uart_rx_event(size);
  else if (huart->Instance == USART1)
    rk_link_debug_uart_rx_event(size);
  else if (huart->Instance == USART2)
    ops_link_rx_event(size);
  else if (huart->Instance == USART3)
    motor_bus_x42s_rx_event();
#if SERVO_ENABLE
  else if (huart->Instance == USART6)
    servo_rx_chunk(size);
#endif
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM14 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM14)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  fault_capture(0x100U);
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
