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
#include "radar_obstacle.h"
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
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
/* UART2 Receive Buffer (from Maix) */
#define UART2_BUF_SIZE 128
uint8_t uart2_rx_buf[UART2_BUF_SIZE];
uint8_t uart2_rx_idx = 0;
uint8_t uart2_rx_byte = 0;
volatile uint8_t uart2_line_complete = 0;

/* UART1 Receive Buffer (from Chassis) */
#define ODOM_FRAME_LEN 43
#define DONE_FRAME_LEN 11
uint8_t uart1_rx_buf[64];
uint8_t uart1_rx_idx = 0;
uint8_t uart1_rx_byte = 0;
volatile uint8_t uart1_frame_ready = 0;
volatile uint8_t motion_done = 0;

/* USART3 Receive Buffer (from Radar) */
#define RADAR_FRAME_LEN 14
uint8_t uart3_rx_buf[64];
uint8_t uart3_rx_idx = 0;
uint8_t uart3_rx_byte = 0;
float radar_distance = 0.0f;
float radar_angle = 0.0f;
volatile uint8_t radar_data_ready = 0;
volatile uint8_t radar_parsing_enabled = 0;

/* Control States */
typedef enum { ODOM_IDLE, ODOM_REQUESTED, ODOM_DONE } OdomTaskState_t;
OdomTaskState_t odom_task_state = ODOM_IDLE;

typedef enum {
  SEQ_IDLE,
  SEQ_STEP1_STRAFE_RIGHT,
  SEQ_STEP2_MOVE_FORWARD,
  SEQ_STEP3_STRAFE_LEFT,
  SEQ_DONE,
  SEQ_SPECIAL1_TURN,
  SEQ_SPECIAL1_ARC1,
  SEQ_SPECIAL1_ARC2,
  SEQ_SPECIAL1_ARC3,
  SEQ_SPECIAL1_ARC4,
  SEQ_SPECIAL_FORWARD,
  SEQ_SPECIAL_TURN,
  SEQ_SPECIAL_ARC,
  SEQ_SPECIAL2_STRAFE_RIGHT,
  SEQ_SPECIAL2_FORWARD,
  SEQ_SPECIAL2_STRAFE_LEFT,
  SEQ_SPECIAL3_TURN_RIGHT,
  SEQ_SPECIAL3_FORWARD,
  SEQ_SPECIAL3_TURN_LEFT1,
  SEQ_SPECIAL3_ARC,
  SEQ_SPECIAL3_TURN_LEFT2,
  /* 第6个弯道相关的状态 */
  SEQ_SPECIAL6_SCANNING,
  SEQ_SPECIAL6_ROUTE_A_STEP1,
  SEQ_SPECIAL6_ROUTE_A_STEP2,
  SEQ_SPECIAL6_ROUTE_A_STEP3,
  SEQ_SPECIAL6_ROUTE_B_STEP1,
  SEQ_SPECIAL6_ROUTE_B_STEP2,
  SEQ_SPECIAL6_ROUTE_B_STEP3,
  SEQ_SPECIAL6_COMMON_FORWARD,
  SEQ_SPECIAL6_COMMON_ARC
} MoveSequenceState_t;
MoveSequenceState_t move_seq_state = SEQ_IDLE;
uint8_t stop_cmd_count = 0;
uint16_t corner_count = 0;
uint8_t was_blind_turning = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&uart3_rx_byte, 1);

  /* Send Beijing Time via USART3 */
  char time_msg[] = "Beijing Time: 2026-03-24 11:13:56\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)time_msg, strlen(time_msg), 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 执行雷达扫描状态轮询 (内部带IDLE速退) */
    Radar_UpdateObstacleScan();

    /* 只有在非扫描期间（空闲或已完成扫描）才解析摄像头指令 */
    if ((Radar_GetScanState() == RADAR_SCAN_IDLE ||
         Radar_GetScanState() == RADAR_SCAN_DONE) &&
        uart2_line_complete) {
      if (move_seq_state == SEQ_IDLE || move_seq_state == SEQ_DONE) {
        int vx_int, vy_int, w_int;
        if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int, &vy_int,
                   &w_int) == 3) {
          HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);

          if (vx_int == 0 && vy_int == 0 && (w_int == 7000 || w_int == -7000)) {
            if (!was_blind_turning) {
              corner_count++;
              was_blind_turning = 1;
              // 第1个直角弯：执行特殊固定路线 (左转90度 + 4个S圆弧)
              if (corner_count == 1) {
                Dcar_SendRot(0.0f, 0.0f, -90.0f, 20.0f);
                move_seq_state = SEQ_SPECIAL1_TURN;
                motion_done = 0;
              }

              if (corner_count == 3) {
                Dcar_SendPos(0.23f, 0.0f, 0.0f, 20.0f);
                move_seq_state = SEQ_SPECIAL2_STRAFE_RIGHT;
                motion_done = 0;
              }

              if (corner_count == 4) {
                Dcar_SendRot(0.0f, 0.0f, 90.0f, 20.0f);
                move_seq_state = SEQ_SPECIAL3_TURN_RIGHT;
                motion_done = 0;
              }

              if (corner_count == 6) {
                Radar_StartScan();
                move_seq_state = SEQ_SPECIAL6_SCANNING;
              }
            }
          } else if (vy_int != 0) {
            was_blind_turning = 0;
          }

          if (move_seq_state == SEQ_IDLE || move_seq_state == SEQ_DONE) {
            if (vx_int != 0 || vy_int != 0 || w_int != 0) {
              move_seq_state = SEQ_IDLE;
              stop_cmd_count = 0;

              float vx_in = vx_int / 100.0f;
              float vy_in = vy_int / 100.0f;
              float w_in = w_int / 100.0f;
              Dcar_SendVel((vx_in / 100.0f) * 40.0f, (vy_in / 100.0f) * 40.0f,
                           (w_in / 100.0f) * 40.0f);
            } else {
              Dcar_SendVel(0, 0, 0);
            }
          }
        }
      }
      uart2_line_complete = 0;
    }

    if (move_seq_state == SEQ_SPECIAL6_SCANNING &&
        Radar_GetScanState() == RADAR_SCAN_DONE) {
      if (Radar_GetLeftZeroCount() >= 10 || Radar_GetRightZeroCount() >= 10) {
        if (Radar_GetLeftZeroCount() > Radar_GetRightZeroCount()) {
          Dcar_SendPos(-0.6f, 0.0f, 0.0f, 20.0f);
          move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP1;
          motion_done = 0;
        } else {
          Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
          move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP1;
          motion_done = 0;
        }
      } else {
        if (Radar_GetLeftDist() < Radar_GetRightDist()) {
          Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
          move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP1;
          motion_done = 0;
        } else {
          Dcar_SendPos(-0.6f, 0.0f, 0.0f, 20.0f);
          move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP1;
          motion_done = 0;
        }
      }
    }

    if ((Radar_GetScanState() == RADAR_SCAN_IDLE ||
         Radar_GetScanState() == RADAR_SCAN_DONE) &&
        motion_done) {
      motion_done = 0;
      if (move_seq_state == SEQ_SPECIAL1_TURN) {
        // 第1个拐角：完成左转90度，开始0.07m 顺时针180度 (正值=顺时针)
        Dcar_SendArc(0.11f, 180.0f, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC1;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC1) {
        // 完成顺时针180度，开始0.07m 逆时针180度 (负值=逆时针)
        Dcar_SendArc(0.11f, -180.0f, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC2;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC2) {
        // 完成逆时针180度，再次开始0.07m 顺时针180度
        Dcar_SendArc(0.11f, 180.0f, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC3;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC3) {
        // 完成顺时针180度，再次开始0.07m 逆时针180度
        Dcar_SendArc(0.11f, -180.0f, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC4;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC4) {
        // 第1个拐角：全部多圆弧序列完成，返回空闲状态接管巡线
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL_FORWARD) {
        // 其他弯道(原来的通用逻辑, 如果有)
        Dcar_SendRot(0.0f, 0.0f, -90.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL_TURN;
      } else if (move_seq_state == SEQ_SPECIAL_TURN) {
        // 转弯完成，返回空闲状态
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL_ARC) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_RIGHT) {
        Dcar_SendPos(0.0f, 1.45f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL2_FORWARD) {
        Dcar_SendPos(-0.3f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_STRAFE_LEFT;
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_LEFT) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL3_TURN_RIGHT) {
        // 第4个拐角：完成右转90度，开始前进0.2m
        Dcar_SendPos(0.0f, 0.2f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL3_FORWARD) {
        // 完成前进0.2m，开始左转90度
        Dcar_SendRot(0.0f, 0.0f, -90.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_TURN_LEFT1;
      } else if (move_seq_state == SEQ_SPECIAL3_TURN_LEFT1) {
        // 完成左转90度，开始以0.2m为半径顺时针180度圆弧(180.0f=顺时针)
        Dcar_SendArc(0.2f, 170.0f, 8.0f);
        move_seq_state = SEQ_SPECIAL3_ARC;
      } else if (move_seq_state == SEQ_SPECIAL3_ARC) {
        // 完成圆弧，再次左转90度
        Dcar_SendRot(0.0f, 0.0f, -90.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_TURN_LEFT2;
      } else if (move_seq_state == SEQ_SPECIAL3_TURN_LEFT2) {
        // 全部完成，恢复巡线
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      }
      else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP1) {
        Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP2) {
        Dcar_SendPos(-0.6f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP3;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP3) {
        // 完成障碍物左偏绕行，增加固定逻辑：向前执行 0.75m
        Dcar_SendPos(0.0f, 0.75f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_COMMON_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP1) {
        Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP2) {
        Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP3;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP3) {
        // 完成障碍物右偏绕行，增加固定逻辑：向前执行 0.75m
        Dcar_SendPos(0.0f, 0.75f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_COMMON_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL6_COMMON_FORWARD) {
        // 完成 0.75m 前进，开始以 0.1m 为圆心走逆时针 170 度圆弧 (-170.0f = 逆时针)
        Dcar_SendArc(0.1f, -170.0f, 10.0f);
        move_seq_state = SEQ_SPECIAL6_COMMON_ARC;
      } else if (move_seq_state == SEQ_SPECIAL6_COMMON_ARC) {
        // 全部完成，恢复正常巡线
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        Radar_Reset();
      }
    }

    HAL_Delay(10);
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
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED0_Pin */
  GPIO_InitStruct.Pin = LED0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED0_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    if (uart2_rx_byte == '\n' || uart2_rx_byte == '\r') {
      if (uart2_rx_idx > 0) {
        uart2_rx_buf[uart2_rx_idx] = '\0';
        uart2_line_complete = 1;
        uart2_rx_idx = 0;
      }
    } else if (uart2_rx_idx < UART2_BUF_SIZE - 1) {
      uart2_rx_buf[uart2_rx_idx++] = uart2_rx_byte;
    }
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  } else if (huart->Instance == USART1) {
    uart1_rx_buf[uart1_rx_idx++] = uart1_rx_byte;
    if (uart1_rx_buf[0] != 0xDF) {
      uart1_rx_idx = 0;
    } else if (uart1_rx_idx >= DONE_FRAME_LEN && uart1_rx_buf[3] == 0x6F) {
      if (uart1_rx_buf[6] == 0xFF && uart1_rx_buf[7] == 0x00)
        motion_done = 1;
      uart1_rx_idx = 0;
    } else if (uart1_rx_idx >= ODOM_FRAME_LEN) {
      if (uart1_rx_buf[3] == 0x6C && uart1_rx_buf[4] == 0x80)
        uart1_frame_ready = 1;
      uart1_rx_idx = 0;
    }
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  } else if (huart->Instance == USART3) {
    if (radar_parsing_enabled) {
      uart3_rx_buf[uart3_rx_idx++] = uart3_rx_byte;
      if (uart3_rx_idx == 1 && uart3_rx_buf[0] != 0xAA) {
        uart3_rx_idx = 0;
      } else if (uart3_rx_idx == 2 && uart3_rx_buf[1] != 0x55) {
        uart3_rx_idx = 0;
      } else if (uart3_rx_idx >= RADAR_FRAME_LEN) {
        if (uart3_rx_buf[2] == 0x06 && uart3_rx_buf[3] == 0xA2) {
          uint8_t sum = 0;
          for (int i = 0; i < 12; i++) sum += uart3_rx_buf[i];
          if (sum == uart3_rx_buf[12]) {
            uint16_t dist_raw = uart3_rx_buf[6] | (uart3_rx_buf[7] << 8);
            uint16_t angle_raw = uart3_rx_buf[8] | (uart3_rx_buf[9] << 8);
            radar_distance = dist_raw * 0.01f;
            radar_angle = (int16_t)angle_raw * 0.01f;
            radar_data_ready = 1;
          }
        }
        uart3_rx_idx = 0;
      }
    } else {
      uart3_rx_idx = 0;
    }
    HAL_UART_Receive_IT(&huart3, (uint8_t *)&uart3_rx_byte, 1);
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
