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

/* Control States */
typedef enum { ODOM_IDLE, ODOM_REQUESTED, ODOM_DONE } OdomTaskState_t;
OdomTaskState_t odom_task_state = ODOM_IDLE;

typedef enum {
  SEQ_IDLE,
  SEQ_STEP1_STRAFE_RIGHT,
  SEQ_STEP2_MOVE_FORWARD,
  SEQ_STEP3_STRAFE_LEFT,
  SEQ_DONE
} MoveSequenceState_t;
MoveSequenceState_t move_seq_state = SEQ_IDLE;

uint8_t stop_cmd_count = 0;

/* Function Prototypes */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);

int main(void) {
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();

  HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);

  while (1) {
    if (uart2_line_complete) {
      // 只有在空闲或完成锁定时才响指令
      if (move_seq_state == SEQ_IDLE || move_seq_state == SEQ_DONE) {
        int vx_int, vy_int, w_int;
        if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int, &vy_int, &w_int) == 3) {
          HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);

          if (vx_int != 0 || vy_int != 0 || w_int != 0) {
            move_seq_state = SEQ_IDLE;
            stop_cmd_count = 0;
            
            float vx_in = vx_int / 100.0f;
            float vy_in = vy_int / 100.0f;
            float w_in = w_int / 100.0f;
            Dcar_SendVel((vx_in / 100.0f) * 40.0f, (vy_in / 100.0f) * 40.0f, (w_in / 100.0f) * 40.0f);
          } else {
            if (move_seq_state == SEQ_IDLE) {
              if (stop_cmd_count < 10) {
                stop_cmd_count++;
                Dcar_SendVel(0, 0, 0); 
              } else {
                Dcar_SendPos(0.3f, 0.0f, 0.0f, 20.0f); 
                move_seq_state = SEQ_STEP1_STRAFE_RIGHT;
                motion_done = 0;
              }
            } else {
              Dcar_SendVel(0, 0, 0);
            }
          }
        }
      }
      uart2_line_complete = 0;
    }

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
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
  HAL_GPIO_WritePin(LED0_GPIO_Port, LED0_Pin, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = LED0_Pin; GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP; GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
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
  if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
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
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (huart->Instance == USART1) {
    __HAL_RCC_USART1_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_9; GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH; HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_10; GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0); HAL_NVIC_EnableIRQ(USART1_IRQn);
  } else if (huart->Instance == USART2) {
    __HAL_RCC_USART2_CLK_ENABLE(); __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_2; GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH; HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_InitStruct.Pin = GPIO_PIN_3; GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0); HAL_NVIC_EnableIRQ(USART2_IRQn);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    if (uart2_rx_byte == '\n' || uart2_rx_byte == '\r') {
      if (uart2_rx_idx > 0) {
        uart2_rx_buf[uart2_rx_idx] = '\0'; uart2_line_complete = 1; uart2_rx_idx = 0;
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
      if (uart1_rx_buf[6] == 0xFF && uart1_rx_buf[7] == 0x00) motion_done = 1;
      uart1_rx_idx = 0;
    } else if (uart1_rx_idx >= ODOM_FRAME_LEN) {
      if (uart1_rx_buf[3] == 0x6C && uart1_rx_buf[4] == 0x80) uart1_frame_ready = 1;
      uart1_rx_idx = 0;
    }
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_rx_byte, 1);
  }
}

void Error_Handler(void) {
  while (1) {
    HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin);
    for (volatile int i = 0; i < 100000; i++);
  }
}
