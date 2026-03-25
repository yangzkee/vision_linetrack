/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 */
/* USER CODE END Header */
#include "main.h"
#include "dcar_ctrl.h"
#include <stdio.h>
#include <string.h>

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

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
  SEQ_SPECIAL_FORWARD,
  SEQ_SPECIAL_TURN,
  SEQ_SPECIAL2_STRAFE_RIGHT,
  SEQ_SPECIAL2_FORWARD,
  SEQ_SPECIAL2_STRAFE_LEFT,
  SEQ_SPECIAL3_TURN_RIGHT,
  SEQ_SPECIAL3_FORWARD1,
  SEQ_SPECIAL3_STRAFE_LEFT,
  SEQ_SPECIAL3_FORWARD2,
  SEQ_SPECIAL3_STRAFE_RIGHT
} MoveSequenceState_t;
MoveSequenceState_t move_seq_state = SEQ_IDLE;

typedef enum {
  RADAR_TEST_IDLE,
  RADAR_TEST_TURN_LEFT_30,
  RADAR_TEST_WAIT_LEFT_DONE,
  RADAR_TEST_DELAY_LEFT,
  RADAR_TEST_SAMPLING_LEFT,
  RADAR_TEST_TURN_RIGHT_60,
  RADAR_TEST_WAIT_RIGHT_DONE,
  RADAR_TEST_DELAY_RIGHT,
  RADAR_TEST_SAMPLING_RIGHT,
  RADAR_TEST_TURN_BACK_30,
  RADAR_TEST_COMPARE,
  RADAR_TEST_DONE
} RadarTestState_t;
RadarTestState_t radar_test_state = RADAR_TEST_TURN_LEFT_30;

float left_median_dist = 0.0f;
float right_median_dist = 0.0f;
float radar_samples[10];
uint8_t sample_count = 0;
uint32_t delay_start_tick = 0;
uint32_t last_blink_tick = 0;

uint8_t stop_cmd_count = 0;
uint16_t corner_count = 0;
uint8_t was_blind_turning = 0;

/* Function Prototypes */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);

static void bubble_sort(float arr[], int n) {
  for (int i = 0; i < n - 1; i++) {
    for (int j = 0; j < n - i - 1; j++) {
      if (arr[j] > arr[j + 1]) {
        float temp = arr[j];
        arr[j] = arr[j + 1];
        arr[j + 1] = temp;
      }
    }
  }
}

int main(void) {
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();

  HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
  HAL_UART_Receive_IT(&huart3, (uint8_t *)&uart3_rx_byte, 1);

  /* Send Beijing Time via USART3 */
  char time_msg[] = "Beijing Time: 2026-03-24 11:13:56\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)time_msg, strlen(time_msg), 100);

  while (1) {
    /* 雷达避障测试逻辑 (优先级高于巡线) */
    if (radar_test_state != RADAR_TEST_IDLE) {
      if (radar_test_state == RADAR_TEST_TURN_LEFT_30) {
        Dcar_SendRot(0.0f, 0.0f, -45.0f, 20.0f); // 左转 45
        motion_done = 0;
        radar_test_state = RADAR_TEST_WAIT_LEFT_DONE;
      } else if (radar_test_state == RADAR_TEST_WAIT_LEFT_DONE) {
        if (motion_done) {
          motion_done = 0;
          delay_start_tick = HAL_GetTick();
          radar_test_state = RADAR_TEST_DELAY_LEFT;
        }
      } else if (radar_test_state == RADAR_TEST_DELAY_LEFT) {
        if (HAL_GetTick() - delay_start_tick >= 500) {
          radar_parsing_enabled = 1;
          sample_count = 0;
          radar_test_state = RADAR_TEST_SAMPLING_LEFT;
        }
      } else if (radar_test_state == RADAR_TEST_SAMPLING_LEFT) {
        if (radar_data_ready) {
          radar_data_ready = 0;
          // 丢弃无效数据 (距离和角度均为0)
          if (radar_distance != 0.0f || radar_angle != 0.0f) {
            radar_samples[sample_count++] = radar_distance;
            if (sample_count >= 10) {
              // 计算中位数
              bubble_sort(radar_samples, 10);
              left_median_dist = (radar_samples[4] + radar_samples[5]) / 2.0f;
              radar_parsing_enabled = 0;
              radar_test_state = RADAR_TEST_TURN_RIGHT_60;
            }
          }
        }
      } else if (radar_test_state == RADAR_TEST_TURN_RIGHT_60) {
        Dcar_SendRot(0.0f, 0.0f, 90.0f, 20.0f); // 右转 90 (到达相对原位 +45)
        motion_done = 0;
        radar_test_state = RADAR_TEST_WAIT_RIGHT_DONE;
      } else if (radar_test_state == RADAR_TEST_WAIT_RIGHT_DONE) {
        if (motion_done) {
          motion_done = 0;
          delay_start_tick = HAL_GetTick();
          radar_test_state = RADAR_TEST_DELAY_RIGHT;
        }
      } else if (radar_test_state == RADAR_TEST_DELAY_RIGHT) {
        if (HAL_GetTick() - delay_start_tick >= 500) {
          radar_parsing_enabled = 1;
          sample_count = 0;
          radar_test_state = RADAR_TEST_SAMPLING_RIGHT;
        }
      } else if (radar_test_state == RADAR_TEST_SAMPLING_RIGHT) {
        if (radar_data_ready) {
          radar_data_ready = 0;
          // 丢弃无效数据
          if (radar_distance != 0.0f || radar_angle != 0.0f) {
            radar_samples[sample_count++] = radar_distance;
            if (sample_count >= 10) {
              bubble_sort(radar_samples, 10);
              right_median_dist = (radar_samples[4] + radar_samples[5]) / 2.0f;
              radar_parsing_enabled = 0;
              radar_test_state = RADAR_TEST_TURN_BACK_30;
            }
          }
        }
      } else if (radar_test_state == RADAR_TEST_TURN_BACK_30) {
        Dcar_SendRot(0.0f, 0.0f, -45.0f, 20.0f); // 回到原位 (左转 45)
        motion_done = 0;
        radar_test_state = RADAR_TEST_COMPARE;
      } else if (radar_test_state == RADAR_TEST_COMPARE) {
        if (motion_done) {
          motion_done = 0;
          if (right_median_dist > left_median_dist) {
            // 右边空间大，LED0 长亮 (RESET 为亮)
            HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_RESET);
          }
          radar_test_state = RADAR_TEST_DONE;
        }
      } else if (radar_test_state == RADAR_TEST_DONE) {
        // 左边空间大或相等时，LED1秒闪烁
        if (left_median_dist >= right_median_dist) {
          if (HAL_GetTick() - last_blink_tick >= 1000) {
            HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
            last_blink_tick = HAL_GetTick();
          }
        }
      }
    }

    /* 只有在 RADAR_TEST_IDLE 状态下才处理摄像头指令 */
    if (radar_test_state == RADAR_TEST_IDLE && uart2_line_complete) {
      // 只有在空闲或完成锁定时才响指令
      if (move_seq_state == SEQ_IDLE || move_seq_state == SEQ_DONE) {
        int vx_int, vy_int, w_int;
        if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int, &vy_int,
                   &w_int) == 3) {
          HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);

          if (vx_int == 0 && vy_int == 0 && (w_int == 7000 || w_int == -7000)) {
            if (!was_blind_turning) {
              corner_count++;
              was_blind_turning = 1;

              // 第1个直角弯：执行特殊固定路线 (直行120cm + 左转90度)
              if (corner_count == 1) {
                Dcar_SendPos(0.0f, 1.2f, 0.0f, 20.0f);
                move_seq_state = SEQ_SPECIAL_FORWARD;
                motion_done = 0;
              }

              // 第3个直角弯：执行特殊固定路线 (右平移23cm + 直行145cm +
              // 左平移23cm)
              if (corner_count == 3) {
                Dcar_SendPos(0.23f, 0.0f, 0.0f, 20.0f);
                move_seq_state = SEQ_SPECIAL2_STRAFE_RIGHT;
                motion_done = 0;
              }

              // 第4个直角弯：执行特殊固定路线
              // (右转90+前行20+左移30+前行30+右移30)
              if (corner_count == 4) {
                Dcar_SendRot(0.0f, 0.0f, 90.0f, 20.0f);
                move_seq_state = SEQ_SPECIAL3_TURN_RIGHT;
                motion_done = 0;
              }
            }
          } else if (vy_int != 0) {
            // 只有当重新检测到前进速度（vy !=
            // 0，即回到巡线状态）时，才重置标志位 这样可以避免在转弯脉冲期间的
            // 0,0,0 等待指令误触发重复计数
            was_blind_turning = 0;
          }

          // 只有在空闲或完成状态下，才处理正常的摄像头速度指令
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
              /* 开始走固定路线的逻辑 - 已注释 */
              Dcar_SendVel(0, 0, 0);
            }
          }
        }
      }
      uart2_line_complete = 0;
    }

    if (motion_done) {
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
    }

    /* 走固定路线的后续步进逻辑 - 已注释
    if (motion_done) {
      motion_done = 0;
      if (move_seq_state == SEQ_STEP1_STRAFE_RIGHT) {
        Dcar_SendPos(0.0f, 1.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_STEP2_MOVE_FORWARD;
      } else if (move_seq_state == SEQ_STEP2_MOVE_FORWARD) {
        Dcar_SendPos(-0.3f, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_STEP3_STRAFE_LEFT;
      } else if (move_seq_state == SEQ_STEP3_STRAFE_LEFT) {
        move_seq_state = SEQ_DONE;
        stop_cmd_count = 0;
      }
    }
    */

    HAL_Delay(10);
  }
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    Error_Handler();
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
    Error_Handler();
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = LED0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED0_GPIO_Port, &GPIO_InitStruct);
}

void MX_USART1_UART_Init(void) {
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
    Error_Handler();
}

void MX_USART2_UART_Init(void) {
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
    Error_Handler();
}

void MX_USART3_UART_Init(void) {
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
    Error_Handler();
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (huart->Instance == USART1) {
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  } else if (huart->Instance == USART2) {
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  } else if (huart->Instance == USART3) {
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_NVIC_SetPriority(USART3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
  }
}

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

void Error_Handler(void) {
  while (1) {
    HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
    for (volatile int i = 0; i < 100000; i++)
      ;
  }
}
