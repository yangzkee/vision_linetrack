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
#include "radar_obstacle.h"
#include <stdlib.h>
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
uint8_t blind_turn_release_count = 0;
uint8_t map_type = 0; // 0: Unknown, 1: Map 1 (Neg Spin), 2: Map 2 (Pos Spin)

uint32_t cam_start_time_ms = 0;
uint8_t has_cam_started = 0;

uint8_t pending_lora_type = 0; // 1: LAP, 2: STOP
uint32_t pending_lora_time_ms = 0;

uint8_t speed_limit_active = 0; // 第四个路口后激活限速保护

#define VISION_CMD_SCALE 100.0f
#define CHASSIS_MAX_LINEAR_SPEED 40.0f
#define CHASSIS_MAX_ANGULAR_SPEED 40.0f
#define POST_CORNER_VY_LIMIT 50.0f
#define BLIND_TURN_RELEASE_VY_MIN_RAW 1500
#define BLIND_TURN_RELEASE_W_MAX_RAW 2500
#define BLIND_TURN_RELEASE_FRAMES 6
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
  MX_LPUART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART4_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&uart3_rx_byte, 1);

  /* 保持与 planA 行为一致 */
  char time_msg[] = "Beijing Time: 2026-03-24 11:13:56\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)time_msg, strlen(time_msg), 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Radar_UpdateObstacleScan();

    if ((Radar_GetScanState() == RADAR_SCAN_IDLE ||
         Radar_GetScanState() == RADAR_SCAN_DONE) &&
        uart2_line_complete) {
      if (strncmp((char *)uart2_rx_buf, "TIME:", 5) == 0) {
        if (pending_lora_type > 0) {
          char lora_msg[64];
          uint32_t elapsed_ms = (has_cam_started && (pending_lora_time_ms >= cam_start_time_ms)) ? (pending_lora_time_ms - cam_start_time_ms) : 0;
          uint32_t run_time = elapsed_ms / 1000;
          uint32_t mins = run_time / 60;
          uint32_t secs = run_time % 60;
          
          char* prefix = (pending_lora_type == 1) ? "LAP" : "STOP";
          // 剔除 TIME: 的前缀以及换行符直接使用后面的北京时间进行拼接
          snprintf(lora_msg, sizeof(lora_msg), "%s %lu:%02lu %.19s\r\n", prefix,
                   (unsigned long)mins, (unsigned long)secs,
                   (char *)uart2_rx_buf + 5);
          
          extern UART_HandleTypeDef huart4;
          HAL_UART_Transmit(&huart4, (uint8_t*)lora_msg, strlen(lora_msg), 100);
          pending_lora_type = 0;
        }
      } else if (move_seq_state == SEQ_IDLE || move_seq_state == SEQ_DONE) {
        int vx_int, vy_int, w_int;
        if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int, &vy_int,
                   &w_int) == 3) {
          if (!has_cam_started) {
            cam_start_time_ms = HAL_GetTick();
            has_cam_started = 1;
          }
          HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);

          if (vx_int == 0 && vy_int == 0 && (w_int == 7000 || w_int == -7000)) {
            if (!was_blind_turning) {
              corner_count++;
              was_blind_turning = 1;
              blind_turn_release_count = 0;

              if (corner_count == 1) {
                if (w_int < 0) {
                  map_type = 1; // 视觉负数 -> 地图一
                  Dcar_SendRot(0.0f, 0.0f, -90.0f, 20.0f); // 地图一左转 90 (负数)
                } else if (w_int > 0) {
                  map_type = 2; // 视觉正数 -> 地图二
                  Dcar_SendRot(0.0f, 0.0f, 90.0f, 20.0f);  // 地图二右转 90 (正数)
                }
                move_seq_state = SEQ_SPECIAL1_TURN;
                motion_done = 0;
              }

              if (corner_count == 3) {
                float dx = (map_type == 2) ? -0.23f : 0.23f; // 地图二向左(-)，地图一向右(+)
                Dcar_SendPos(dx, 0.0f, 0.0f, 20.0f);
                move_seq_state = SEQ_SPECIAL2_STRAFE_RIGHT;
                motion_done = 0;
              }

              if (corner_count == 4) {
                float angle = (map_type == 2) ? -90.0f : 90.0f; // 地图二左转(-)，地图一右转(+)
                Dcar_SendRot(0.0f, 0.0f, angle, 20.0f);
                move_seq_state = SEQ_SPECIAL3_TURN_RIGHT;
                motion_done = 0;
              }

              if (corner_count == 6) {
                Radar_StartScan();
                move_seq_state = SEQ_SPECIAL6_SCANNING;
              }
            }
          } else if (vx_int == 0 && vy_int == 0 && w_int == 9999) {
            // --- 红框紧急停车特殊脉冲 ---
            pending_lora_type = 2; // 2 代表 STOP 消息
            pending_lora_time_ms = HAL_GetTick();
            
            uint8_t req[1] = {0x77};
            HAL_UART_Transmit(&huart2, req, 1, 10);
            
            // 抹除 9999 参数避免失控，底层自然执行停车
            w_int = 0;
            blind_turn_release_count = 0;
          } else if (was_blind_turning) {
            uint8_t stable_forward_cmd =
                (vy_int >= BLIND_TURN_RELEASE_VY_MIN_RAW) &&
                (abs(w_int) <= BLIND_TURN_RELEASE_W_MAX_RAW);

            if (stable_forward_cmd) {
              if (blind_turn_release_count < BLIND_TURN_RELEASE_FRAMES) {
                blind_turn_release_count++;
              }

              if (blind_turn_release_count >= BLIND_TURN_RELEASE_FRAMES) {
                was_blind_turning = 0;
                blind_turn_release_count = 0;
              }
            } else {
              blind_turn_release_count = 0;
            }
          }

          if (move_seq_state == SEQ_IDLE || move_seq_state == SEQ_DONE) {
            if (vx_int != 0 || vy_int != 0 || w_int != 0) {
              move_seq_state = SEQ_IDLE;
              stop_cmd_count = 0;

              float vx_in = vx_int / VISION_CMD_SCALE;
              float vy_in = vy_int / VISION_CMD_SCALE;
              float w_in = w_int / VISION_CMD_SCALE;
              
              // --- 限速控制逻辑 ---
              // Maix 发送的是百分比速度 * 100，例如 40.0 会发成 4000。
              // 因此这里恢复后的 vy_in 单位是 100/40/20 这一档，不是 0.5。
              if (speed_limit_active && vy_in > POST_CORNER_VY_LIMIT) {
                vy_in = POST_CORNER_VY_LIMIT;
              }

              Dcar_SendVel((vx_in / 100.0f) * CHASSIS_MAX_LINEAR_SPEED,
                           (vy_in / 100.0f) * CHASSIS_MAX_LINEAR_SPEED,
                           (w_in / 100.0f) * CHASSIS_MAX_ANGULAR_SPEED);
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
        // 地图一第一个圆弧是右转(+180)，地图二是左转(-180)
        float angle = (map_type == 2) ? -180.0f : 180.0f;
        Dcar_SendArc(0.11f, angle, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC1;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC1) {
        float angle = (map_type == 2) ? 180.0f : -180.0f;
        Dcar_SendArc(0.11f, angle, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC2;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC2) {
        float angle = (map_type == 2) ? -180.0f : 180.0f;
        Dcar_SendArc(0.11f, angle, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC3;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC3) {
        float angle = (map_type == 2) ? 180.0f : -180.0f;
        Dcar_SendArc(0.11f, angle, 5.0f);
        move_seq_state = SEQ_SPECIAL1_ARC4;
      } else if (move_seq_state == SEQ_SPECIAL1_ARC4) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        
        // --- 第一动作完成后请求北京时间，稍后一起通过 LoRa 发送 ---
        extern uint8_t pending_lora_type;
        extern uint32_t pending_lora_time_ms;
        pending_lora_type = 1; // 1 代表 LAP 截断消息
        pending_lora_time_ms = HAL_GetTick();
        
        uint8_t req[1] = {0x77};
        HAL_UART_Transmit(&huart2, req, 1, 10);
      } else if (move_seq_state == SEQ_SPECIAL_FORWARD) {
        Dcar_SendRot(0.0f, 0.0f, -90.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL_TURN;
      } else if (move_seq_state == SEQ_SPECIAL_TURN) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL_ARC) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_RIGHT) {
        Dcar_SendPos(0.0f, 1.45f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL2_FORWARD) {
        float dx = (map_type == 2) ? 0.3f : -0.3f; // 地图二向右(+)，地图一向左(-)
        Dcar_SendPos(dx, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_STRAFE_LEFT;
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_LEFT) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
      } else if (move_seq_state == SEQ_SPECIAL3_TURN_RIGHT) {
        Dcar_SendPos(0.0f, 0.2f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL3_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL3_FORWARD) {
        float angle = (map_type == 2) ? 90.0f : -90.0f; // 地图二右转(+)，地图一左转(-)
        Dcar_SendRot(0.0f, 0.0f, angle, 20.0f);
        move_seq_state = SEQ_SPECIAL3_TURN_LEFT1;
      } else if (move_seq_state == SEQ_SPECIAL3_TURN_LEFT1) {
        float angle = (map_type == 2) ? -170.0f : 170.0f; // 地图二左转圆弧(-)，地图一右转(+)
        Dcar_SendArc(0.2f, angle, 8.0f);
        move_seq_state = SEQ_SPECIAL3_ARC;
      } else if (move_seq_state == SEQ_SPECIAL3_ARC) {
        float angle = (map_type == 2) ? 90.0f : -90.0f; // 地图二右转(+)，地图一左转(-)
        Dcar_SendRot(0.0f, 0.0f, angle, 20.0f);
        move_seq_state = SEQ_SPECIAL3_TURN_LEFT2;
      } else if (move_seq_state == SEQ_SPECIAL3_TURN_LEFT2) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        speed_limit_active = 1; // 完成第四个弯的所有固定动作，开启限速保护
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP1) {
        Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP2) {
        Dcar_SendPos(-0.6f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP3;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP3) {
        Dcar_SendPos(0.0f, 0.75f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_COMMON_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP1) {
        Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP2) {
        Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP3;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP3) {
        Dcar_SendPos(0.0f, 0.75f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL6_COMMON_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL6_COMMON_FORWARD) {
        float angle = (map_type == 2) ? 170.0f : -170.0f; // 地图二右转圆弧(+)，地图一左转圆弧(-)
        Dcar_SendArc(0.1f, angle, 10.0f);
        move_seq_state = SEQ_SPECIAL6_COMMON_ARC;
      } else if (move_seq_state == SEQ_SPECIAL6_COMMON_ARC) {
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

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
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
          for (int i = 0; i < 12; i++) {
            sum += uart3_rx_buf[i];
          }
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
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
