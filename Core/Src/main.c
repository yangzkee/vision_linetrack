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
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dcar_ctrl.h"
#include "lora_telemetry.h"
#include "radar_obstacle.h"
#include <stdint.h>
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
volatile uint8_t radar_trigger_count = 0;
volatile uint8_t radar_requested = 0;
uint8_t radar_response_ready = 0;
volatile uint8_t final_arc_right_count = 0;
volatile uint8_t final_arc_left_count = 0;
volatile uint8_t final_arc_requested = 0;
volatile uint8_t final_arc_direction = 0; // 1: right, 2: left
uint32_t final_arc_step_start_tick = 0;
volatile uint8_t lora_event_count = 0;
volatile uint8_t lora_event_requested = 0;
uint8_t pending_lora_event = 0;
uint32_t pending_lora_event_tick_ms = 0;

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
  SEQ_SPECIAL6_ROUTE_B_STEP3,
  SEQ_FINAL_ARC_FORWARD,
  SEQ_FINAL_ARC_TURN
} MoveSequenceState_t;
MoveSequenceState_t move_seq_state = SEQ_IDLE;
uint8_t stop_cmd_count = 0;
uint16_t corner_count = 0;
uint8_t was_blind_turning = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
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
  MX_UserLED_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART4_UART_Init();
  MX_LPUART1_UART_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  LoraTelemetry_Init(&huart4);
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

    if (lora_event_requested) {
      lora_event_requested = 0;
      if (!LoraTelemetry_HasDepartureStarted()) {
        LoraTelemetry_SetDepartureStartTick(HAL_GetTick());
      }
      pending_lora_event = 1;
      pending_lora_event_tick_ms = HAL_GetTick();
      LoraTelemetry_RequestBeijingTime(&huart2, 3);
    }

    /* 始终解析并执行来自摄像头的指令 (屏蔽单片机状态机) */
    if (uart2_line_complete) {
      int vx_int, vy_int, w_int;
      if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int, &vy_int,
                 &w_int) == 3) {
        if (!LoraTelemetry_HasDepartureStarted() &&
            (vx_int != 0 || vy_int != 0 || w_int != 0)) {
          LoraTelemetry_SetDepartureStartTick(HAL_GetTick());
        }

        // 解析为实际速度并发送给底盘
        float vx_in = (float)vx_int / 100.0f;
        float vy_in = (float)vy_int / 100.0f;
        float w_in = (float)w_int / 100.0f; // 还原 Maix 发来时乘的 100

        /* 将 0-100 的百分比映射到底盘底层需要的数值 (保持与原逻辑一致) */
        /* 屏蔽雷达避障期间视觉发来的干扰 (防拉扯) */
        if ((Radar_GetScanState() == RADAR_SCAN_IDLE || Radar_GetScanState() == RADAR_SCAN_DONE) &&
            move_seq_state == SEQ_IDLE) {
             Dcar_SendVel((vx_in / 100.0f) * 40.0f, (vy_in / 100.0f) * 40.0f, w_in);
        }

      }
      if (maze_enter_flag) {
        /* 进入迷宫触发已保留，后续根据发送时机决定是否在此请求北京时间 */
        maze_enter_flag = 0;
      }

      if (strncmp((char *)uart2_rx_buf, "TIME:", 5) == 0) {
        if (LoraTelemetry_UpdateBeijingTimeFromLine((char *)uart2_rx_buf) &&
            pending_lora_event) {
          LoraTelemetry_SendTelemetryAtTick(pending_lora_event_tick_ms);
          pending_lora_event = 0;
        }
      }

      uart2_line_complete = 0;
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

      uint8_t resp_buf[10];
      memset(resp_buf, resp_byte, 10);
      HAL_UART_Transmit(&huart2, resp_buf, 10, 100);
      Radar_Reset();
    }

    if (final_arc_requested &&
        (Radar_GetScanState() == RADAR_SCAN_IDLE || Radar_GetScanState() == RADAR_SCAN_DONE) &&
        move_seq_state == SEQ_IDLE) {
      final_arc_requested = 0;
      motion_done = 0;
      Dcar_SendPos(0.0f, 0.6f, 0.0f, 20.0f);
      final_arc_step_start_tick = HAL_GetTick();
      move_seq_state = SEQ_FINAL_ARC_FORWARD;
    }

    if (move_seq_state == SEQ_FINAL_ARC_FORWARD &&
        (HAL_GetTick() - final_arc_step_start_tick >= 3000)) {
      motion_done = 0;
      if (final_arc_direction == 1) {
        Dcar_SendArc(0.1f, 180.0f, 10.0f);
      } else if (final_arc_direction == 2) {
        Dcar_SendArc(0.1f, -180.0f, 10.0f);
      }
      final_arc_step_start_tick = HAL_GetTick();
      move_seq_state = SEQ_FINAL_ARC_TURN;
    } else if (move_seq_state == SEQ_FINAL_ARC_TURN &&
               (HAL_GetTick() - final_arc_step_start_tick >= 4000)) {
      move_seq_state = SEQ_IDLE;
      stop_cmd_count = 0;
      final_arc_direction = 0;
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
      } else if (move_seq_state == SEQ_FINAL_ARC_FORWARD) {
        motion_done = 0;
        if (final_arc_direction == 1) {
          Dcar_SendArc(0.1f, 180.0f, 10.0f);
        } else if (final_arc_direction == 2) {
          Dcar_SendArc(0.1f, -180.0f, 10.0f);
        }
        final_arc_step_start_tick = HAL_GetTick();
        move_seq_state = SEQ_FINAL_ARC_TURN;
      } else if (move_seq_state == SEQ_FINAL_ARC_TURN) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        final_arc_direction = 0;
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

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    if (uart2_rx_byte == 0x55) {
      lora_event_count = 0;
      final_arc_right_count = 0;
      final_arc_left_count = 0;
      radar_trigger_count++;
      if (radar_trigger_count >= 5) {
        radar_requested = 1;
        radar_trigger_count = 0;
      }
    } else if (uart2_rx_byte == 0x66) {
      lora_event_count = 0;
      final_arc_right_count = 0;
      final_arc_left_count = 0;
      /* 识别进入迷宫的脉冲信号 */
      maze_enter_count++;
      if (maze_enter_count >= 5) {
        maze_enter_flag = 1;
        maze_enter_count = 0;
      }
    } else if (uart2_rx_byte == 0x88) {
      lora_event_count = 0;
      radar_trigger_count = 0;
      final_arc_right_count++;
      final_arc_left_count = 0;
      if (final_arc_right_count >= 5) {
        final_arc_requested = 1;
        final_arc_direction = 1;
        final_arc_right_count = 0;
      }
    } else if (uart2_rx_byte == 0x44) {
      lora_event_count = 0;
      radar_trigger_count = 0;
      final_arc_left_count++;
      final_arc_right_count = 0;
      if (final_arc_left_count >= 5) {
        final_arc_requested = 1;
        final_arc_direction = 2;
        final_arc_left_count = 0;
      }
    } else if (uart2_rx_byte == 0xA5) {
      radar_trigger_count = 0;
      final_arc_right_count = 0;
      final_arc_left_count = 0;
      lora_event_count++;
      if (lora_event_count >= 5) {
        lora_event_requested = 1;
        lora_event_count = 0;
      }
    } else {
      radar_trigger_count = 0; // 若中间穿插了其他字符，重置计数
      final_arc_right_count = 0;
      final_arc_left_count = 0;
      lora_event_count = 0;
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
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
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
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
