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
#include <stdint.h>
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
UART_HandleTypeDef huart4;

/* USER CODE BEGIN PV */

/* UART2 Receive Buffer (from Maix) */
#define UART2_BUF_SIZE 128
uint8_t uart2_rx_buf[UART2_BUF_SIZE];
uint8_t uart2_rx_idx = 0;
uint8_t uart2_rx_byte = 0;
volatile uint8_t uart2_line_complete = 0;

/* --- 计时器相关变量 --- */
uint32_t start_move_tick = 0;     /* 第一次收到Maix消息的时间戳 */
uint8_t is_timer_running = 0;    /* 计时器是否已启动的标志位 */
uint32_t total_move_duration = 0; /* 实时累计的运动总时间 (ms) */
uint32_t last_lora_test_tick = 0;  /* 用于LoRa测试的心跳计时器 */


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
volatile uint8_t radar_trigger_count = 0;
volatile uint8_t radar_requested = 0;
uint8_t radar_response_ready = 0;

/* Control States */
typedef enum { ODOM_IDLE, ODOM_REQUESTED, ODOM_DONE } OdomTaskState_t;
OdomTaskState_t odom_task_state = ODOM_IDLE;
volatile uint8_t maze_enter_flag = 0;      // 进入迷宫的触发标志
volatile uint8_t maze_enter_count = 0;     // 进入迷宫的脉冲计数

typedef enum {
  SEQ_IDLE,
  SEQ_STEP1_STRAFE_RIGHT,
  SEQ_STEP2_MOVE_FORWARD,
  SEQ_STEP3_STRAFE_LEFT,
  SEQ_DONE,
  SEQ_SPECIAL_FORWARD,
  SEQ_SPECIAL_TURN,
  SEQ_SPECIAL2_STRAFE_RIGHT,
  SEQ_SPECIAL2_FORWARD,
  SEQ_SPECIAL2_STRAFE_LEFT,
  SEQ_SPECIAL3_TURN_RIGHT,
  SEQ_SPECIAL3_FORWARD1,
  SEQ_SPECIAL3_STRAFE_LEFT,
  SEQ_SPECIAL3_FORWARD2,
  SEQ_SPECIAL3_STRAFE_RIGHT,
  /* 第6个弯道相关的状态 */
  SEQ_SPECIAL6_SCANNING,
  SEQ_SPECIAL6_ROUTE_A_STEP1,
  SEQ_SPECIAL6_ROUTE_A_STEP2,
  SEQ_SPECIAL6_ROUTE_A_STEP3,
  SEQ_SPECIAL6_ROUTE_B_STEP1,
  SEQ_SPECIAL6_ROUTE_B_STEP2,
  SEQ_SPECIAL6_ROUTE_B_STEP3
} MoveSequenceState_t;
MoveSequenceState_t move_seq_state = SEQ_IDLE;
uint8_t stop_cmd_count = 0;
uint16_t corner_count = 0;
uint8_t was_blind_turning = 0;
char maze_start_time[32] = {0}; // 用于存储进入迷宫的北京时间

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_UART4_Init(void);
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
  MX_UART4_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&uart3_rx_byte, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 执行雷达扫描状态轮询 (内部带IDLE速退) */
    Radar_UpdateObstacleScan();

    /* 始终解析并执行来自摄像头的指令 (屏蔽单片机状态机) */
    if (uart2_line_complete) {
      /* [计时逻辑] 第一次收到 Maix 的有效数据行时，启动计时器 */
      if (!is_timer_running) {
        start_move_tick = HAL_GetTick();
        is_timer_running = 1;
      }

      int vx_int, vy_int, w_int;
      if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int, &vy_int,
                 &w_int) == 3) {
        // 解析为实际速度并发送给底盘
        float vx_in = (float)vx_int / 100.0f;
        float vy_in = (float)vy_int / 100.0f;
        float w_in = (float)w_int / 100.0f; // 还原 Maix 发来时乘的 100

        /* 将 0-100 的百分比映射到底盘底层需要的数值 (保持与原逻辑一致) */
        Dcar_SendVel((vx_in / 100.0f) * 40.0f, (vy_in / 100.0f) * 40.0f, w_in);
      } 
      if (maze_enter_flag) {
        /* 收到即将进入迷宫的脉冲信号，主动请求北京时间 */
        maze_enter_flag = 0;
        uint8_t req_pulse[10];
        memset(req_pulse, 0x77, 10); // 发送10个0x77作为对时请求
        HAL_UART_Transmit(&huart2, req_pulse, 10, 100);
      }
      if (uart2_line_complete) {
        if (strncmp((char *)uart2_rx_buf, "TIME:", 5) == 0) {
          /* 收到时间回传，存入变量 */
          strncpy(maze_start_time, (char *)uart2_rx_buf + 5, sizeof(maze_start_time) - 1);

          /* 通过 LoRa 模块 (huart4) 转发北京时间 */
          HAL_UART_Transmit(&huart4, (uint8_t *)maze_start_time, strlen(maze_start_time), 100);
          HAL_UART_Transmit(&huart4, (uint8_t *)"\r\n", 2, 10);
        }
        uart2_line_complete = 0;
      }
    }

    /* 实时更新运动总时长 */
    if (is_timer_running) {
      total_move_duration = HAL_GetTick() - start_move_tick;
    }

    /* 识别雷达检测请求并启动扫描 */
    if (radar_requested) {
      radar_requested = 0;
      Radar_Reset();
      Radar_StartScan();
      radar_response_ready = 1; // 标记扫描完成后需要回传信息
    }

    /* 扫描完成后，回传 0x11 (左) 或 0x99 (右) 给 MaixCAM */
    if (radar_response_ready && Radar_GetScanState() == RADAR_SCAN_DONE) {
      radar_response_ready = 0;
      uint8_t resp_byte;
      // 用户逻辑：障碍物在左边回传 0x11，在右边回传 0x99
      if (Radar_GetLeftZeroCount() >= 10 || Radar_GetRightZeroCount() >= 10) {
        if (Radar_GetLeftZeroCount() < Radar_GetRightZeroCount()) {
          resp_byte = 0x11; // 左边 0 少，说明左侧有障碍/更拥挤
        } else {
          resp_byte = 0x99;
        }
      } else {
        if (Radar_GetLeftDist() <= Radar_GetRightDist()) {
          resp_byte = 0x11; // 左边距离更近，左侧有物
        } else {
          resp_byte = 0x99;
        }
      }

      uint8_t resp_buf[3] = {resp_byte, resp_byte, resp_byte};
      HAL_UART_Transmit(&huart2, resp_buf, 3, 100);
      Radar_Reset();
    }

    /* 只有在非雷达扫描期间，才处理巡线序列的步进信号 */
    if ((Radar_GetScanState() == RADAR_SCAN_IDLE ||
         Radar_GetScanState() == RADAR_SCAN_DONE) &&
        motion_done) {
      motion_done = 0;
      if (move_seq_state == SEQ_SPECIAL_FORWARD) {
        // 直行完成，开始左转90度 (W=-90)
        Dcar_SendRot(0.0f, 0.0f, -90.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL_TURN;
      } else if (move_seq_state == SEQ_SPECIAL_TURN) {
        // 转弯完成，返回空闲状态
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_RIGHT) {
        // 第3个弯道：右平移完成，开始直行 145cm
        Dcar_SendPos(0.0f, 1.45f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL2_FORWARD) {
        // 直行完成，开始左平移 23cm
        Dcar_SendPos(-0.23f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_STRAFE_LEFT;
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_LEFT) {
        // 全部完成，恢复巡线
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL3_TURN_RIGHT) {
        // 第4个弯道：右转90完成，开始前进 20cm
        Dcar_SendPos(0.0f, 0.2f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_FORWARD1;
      } else if (move_seq_state == SEQ_SPECIAL3_FORWARD1) {
        // 前进完成，开始左平移 30cm
        Dcar_SendPos(-0.3f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_STRAFE_LEFT;
      } else if (move_seq_state == SEQ_SPECIAL3_STRAFE_LEFT) {
        // 左平移完成，开始继续前进 50cm
        Dcar_SendPos(0.0f, 0.5f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_FORWARD2;
      } else if (move_seq_state == SEQ_SPECIAL3_FORWARD2) {
        // 前进完成，开始右平移 30cm
        Dcar_SendPos(0.3f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_STRAFE_RIGHT;
      } else if (move_seq_state == SEQ_SPECIAL3_STRAFE_RIGHT) {
        // 全部完成，恢复巡线
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      }
      /* 第6个弯道分步逻辑处理 */
      else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP1) {
        // 路线A 第1步(右移)完成，开始第2步(前行70)
        Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP2) {
        // 路线A 第2步完成，开始第3步(左移60)
        Dcar_SendPos(-0.6f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP3;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP3) {
        // 路线A 全部完成，恢复巡线并清除扫描状态
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        Radar_Reset();
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP1) {
        // 路线B 第1步(左移)完成，开始第2步(前行70)
        Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP2) {
        // 路线B 第2步完成，开始第3步(右移60)
        Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP3;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP3) {
        // 路线B 全部完成，恢复巡线并清除扫描状态
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        Radar_Reset();
      }
    }

    /* --- LoRa 模块独立测试逻辑 (已屏蔽) ---
    uint32_t current_tick = HAL_GetTick();
    if (current_tick - last_lora_test_tick >= 1000) {
      last_lora_test_tick = current_tick;
      char *test_msg = "hello\r\n";
      HAL_UART_Transmit(\u0026huart4, (uint8_t *)test_msg, strlen(test_msg), 10);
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
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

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
  HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED0_Pin */
  GPIO_InitStruct.Pin = LED0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED0_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    if (uart2_rx_byte == 0x55) {
      radar_trigger_count++;
      if (radar_trigger_count >= 5) {
        radar_requested = 1;
        radar_trigger_count = 0;
      }
    } else if (uart2_rx_byte == 0x66) {
      /* 识别进入迷宫的脉冲信号 */
      maze_enter_count++;
      if (maze_enter_count >= 5) {
        maze_enter_flag = 1;
        maze_enter_count = 0;
      }
    } else {
      radar_trigger_count = 0; // 若中间穿插了其他字符，重置计数
      if (uart2_rx_byte == '\n' || uart2_rx_byte == '\r') {
        if (uart2_rx_idx > 0) {
          uart2_rx_buf[uart2_rx_idx] = '\0';
          uart2_line_complete = 1;
          uart2_rx_idx = 0;
        }
      } else if (uart2_rx_idx < UART2_BUF_SIZE - 1) {
        uart2_rx_buf[uart2_rx_idx++] = uart2_rx_byte;
      }
    }
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  } else if (huart->Instance == USART1) {
    uart1_rx_buf[uart1_rx_idx++] = uart1_rx_byte;
    if (uart1_rx_buf[0] != 0xDF) {
      uart1_rx_idx = 0;
    } else if (uart1_rx_idx >= DONE_FRAME_LEN && uart1_rx_buf[3] == 0x6F) {
      if (uart1_rx_buf[6] == 0xFF && uart1_rx_buf[7] == 0xFF) {
        motion_done = 1;
        /* 用户诊断：收到底盘回传，LED0 点亮 */
        HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
      }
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

      // 状态机解析雷达协议
      if (uart3_rx_idx == 1 && uart3_rx_buf[0] != 0xAA) {
        uart3_rx_idx = 0;
      } else if (uart3_rx_idx == 2 && uart3_rx_buf[1] != 0x55) {
        uart3_rx_idx = 0;
      } else if (uart3_rx_idx >= RADAR_FRAME_LEN) {
        // 检查固定命令位 06 A2
        if (uart3_rx_buf[2] == 0x06 && uart3_rx_buf[3] == 0xA2) {
          // 计算校验和 (前12字节之和)
          uint8_t sum = 0;
          for (int i = 0; i < 12; i++) {
            sum += uart3_rx_buf[i];
          }

          if (sum == uart3_rx_buf[12]) {
            // 解析数据 (小端序)
            uint16_t dist_raw = uart3_rx_buf[6] | (uart3_rx_buf[7] << 8);
            uint16_t angle_raw = uart3_rx_buf[8] | (uart3_rx_buf[9] << 8);

            radar_distance = dist_raw * 0.01f;
            radar_angle = (int16_t)angle_raw * 0.01f; // 角度可能有正负
            radar_data_ready = 1;

            /* 只有在成功解析出正确协议包时才翻转，辅助诊断 */
            HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
          }
        }
        uart3_rx_idx = 0;
      }
    } else {
      // 未开启解析时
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
