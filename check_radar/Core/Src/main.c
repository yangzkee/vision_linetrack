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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dcar_ctrl.h"
#include <stdio.h>
#include <string.h>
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
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* UART2 Receive Buffer (from Maix) */
#define UART2_BUF_SIZE 128
uint8_t uart2_rx_buf[UART2_BUF_SIZE];
uint8_t uart2_rx_idx = 0;
uint8_t uart2_rx_byte = 0;
volatile uint8_t uart2_line_complete = 0;

/* UART1 Receive Buffer (from Chassis) */
#define ODOM_FRAME_LEN 43
uint8_t uart1_rx_buf[64];
uint8_t uart1_rx_idx = 0;
uint8_t uart1_rx_byte = 0;
volatile uint8_t uart1_frame_ready = 0;

/* ODOM Task State */
typedef enum {
    ODOM_IDLE,
    ODOM_REQUESTED,
    ODOM_DONE
} OdomTaskState_t;
OdomTaskState_t odom_task_state = ODOM_IDLE;
uint8_t stop_cmd_count = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */
void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  /* USER CODE BEGIN 2 */
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (uart2_line_complete) {
      int vx_int, vy_int, w_int;
      if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int, &vy_int,
                 &w_int) == 3) {
        // 数据收到且解析成功
        HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);

        if (vx_int == 0 && vy_int == 0 && w_int == 0) {
          /* 临时注释掉 ODOM 闭环逻辑，后续需要时手动开启
          // 小车收到停止指令，计数器递增
          if (stop_cmd_count < 10) {
            stop_cmd_count++;
          } else {
            // 只有连续收到 10 次停止指令，才进行 ODOM 访问和后续操作
            if (odom_task_state == ODOM_IDLE) {
              Dcar_RequestOdomContinuous(10);
              odom_task_state = ODOM_REQUESTED;
            }
          }
          */
          Dcar_SendVel(0, 0, 0); // 正常发送停止
        } else {
          // 有移动指令，重置停止计数器和任务状态
          stop_cmd_count = 0;
          odom_task_state = ODOM_IDLE;
          
          float vx_in = vx_int / 100.0f;
          float vy_in = vy_int / 100.0f;
          float w_in = w_int / 100.0f;

          float vx_out = (vx_in / 100.0f) * 40.0f;
          float vy_out = (vy_in / 100.0f) * 40.0f;
          float w_out = (w_in / 100.0f) * 40.0f;

          Dcar_SendVel(vx_out, vy_out, w_out);
        }
      }
      uart2_line_complete = 0;
    }

    /* 临时注释掉 ODOM 反馈处理逻辑
    // 处理来自底盘的 ODOM 反馈
    if (odom_task_state == ODOM_REQUESTED && uart1_frame_ready) {
      int32_t pos_x_raw;
      memcpy(&pos_x_raw, &uart1_rx_buf[24], 4);
      
      if (pos_x_raw < 0) {
        Dcar_SendRot(0, 0, 90.0f, 20.0f); // 左转 90 度
      } else if (pos_x_raw > 0) {
        Dcar_SendRot(0, 0, -90.0f, 20.0f); // 右转 90 度
      }
      
      Dcar_RequestOdomSingle(10); // 停止持续回传
      odom_task_state = ODOM_DONE;
      uart1_frame_ready = 0;
    }
    */

    HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED0_Pin */
  GPIO_InitStruct.Pin = LED0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 (Input Detection) */
  GPIO_InitStruct.Pin = INPUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(INPUT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
void MX_USART1_UART_Init(void) {
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief USART2 Initialization Function
 * @param None
 * @retval None
 */
void MX_USART2_UART_Init(void) {
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief UART MSP Initialization
 * This function configures the hardware resources: GPIO, CLOCK, NVIC
 * @param huart: UART handle pointer
 * @retval None
 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (huart->Instance == USART1) {
    /* Peripheral clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  } else if (huart->Instance == USART2) {
    /* Peripheral clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  }
}

/**
 * @brief UART MSP De-Initialization
 * This function freeze the hardware resources: GPIO, CLOCK, NVIC
 * @param huart: UART handle pointer
 * @retval None
 */
void HAL_UART_MspDeInit(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    /* USART1 GPIO Configuration: PA9 -> TX, PA10 -> RX */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9 | GPIO_PIN_10);
  } else if (huart->Instance == USART2) {
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE();

    /* USART2 GPIO Configuration: PA2 -> TX, PA3 -> RX */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2 | GPIO_PIN_3);
  }
}

/**
 * @brief UART receive callback
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    if (uart2_rx_byte == '\n' || uart2_rx_byte == '\r') {
      if (uart2_rx_idx > 0) {
        uart2_rx_buf[uart2_rx_idx] = '\0';
        uart2_line_complete = 1;
        uart2_rx_idx = 0;
      }
    } else {
      if (uart2_rx_idx < UART2_BUF_SIZE - 1) {
        uart2_rx_buf[uart2_rx_idx++] = uart2_rx_byte;
      } else {
        uart2_rx_idx = 0; // Overflow, reset
      }
    }
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  } else if (huart->Instance == USART1) {
    // 自动寻找底盘 ODOM 43 字节定长帧
    uart1_rx_buf[uart1_rx_idx++] = uart1_rx_byte;
    if (uart1_rx_buf[0] != 0xDF) {
        uart1_rx_idx = 0;
    } else if (uart1_rx_idx >= ODOM_FRAME_LEN) {
        if (uart1_rx_buf[3] == 0x6C && uart1_rx_buf[4] == 0x80) {
            uart1_frame_ready = 1;
        }
        uart1_rx_idx = 0;
    }
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  }
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  while (1) {
    HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
    for (volatile int i = 0; i < 100000; i++)
      ; // Fast blink
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
