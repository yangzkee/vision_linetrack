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
volatile uint8_t line_aligned_ready = 0;
volatile uint8_t red_stop_lora_ready = 0;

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
  SEQ_SPECIAL6_ALIGN_BACKUP,
  SEQ_SPECIAL6_ALIGN_ANGLE,
  SEQ_SPECIAL6_ALIGN_CENTER,
  SEQ_SPECIAL6_ALIGN_SETTLE,
  SEQ_SPECIAL6_FORWARD_PUSH,
  SEQ_SPECIAL6_SCANNING,
  SEQ_SPECIAL6_ROUTE_A_STEP1,
  SEQ_SPECIAL6_ROUTE_A_STEP2,
  SEQ_SPECIAL6_ROUTE_A_STEP3,
  SEQ_SPECIAL6_ROUTE_B_STEP1,
  SEQ_SPECIAL6_ROUTE_B_STEP2,
  SEQ_SPECIAL6_ROUTE_B_STEP3,
  SEQ_SPECIAL6_WAIT_LINE_ALIGN,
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
uint8_t post_special1_vy_limit_active = 0; // 第一段小圆弧结束后到第二段固定路线前限速

uint8_t radar_align_stable_count = 0;
uint32_t radar_align_start_ms = 0;
uint32_t radar_align_settle_start_ms = 0;
uint32_t radar_align_last_cmd_ms = 0;
uint32_t post_fixed_route_turn_suppress_until_ms = 0;

#define VISION_CMD_SCALE 100.0f
#define CHASSIS_MAX_LINEAR_SPEED 40.0f
#define CHASSIS_MAX_ANGULAR_SPEED 40.0f
#define POST_CORNER_VY_LIMIT 30.0f
#define SECOND_TO_THIRD_CORNER_VY_LIMIT 20.0f
#define OBSTACLE_ROUTE_VY_LIMIT 20.0f
#define BLIND_TURN_RELEASE_VY_MIN_RAW 1500
#define BLIND_TURN_RELEASE_W_MAX_RAW 2500
#define BLIND_TURN_RELEASE_FRAMES 6
#define POST_FIXED_ROUTE_TURN_SUPPRESS_MS 500U

#define RADAR_ALIGN_STABLE_FRAMES 8
#define RADAR_ALIGN_TIMEOUT_MS 3000
#define RADAR_ALIGN_FORWARD_TIMEOUT_MS 2500
#define RADAR_ALIGN_SETTLE_MS 250
#define RADAR_ALIGN_CMD_LOST_MS 150

/* TALIGN uses X in pixels and A in centi-degrees. */
#define RADAR_ALIGN_X_DEADBAND_PX 4
#define RADAR_ALIGN_ANGLE_DEADBAND_CD 30
#define RADAR_ALIGN_X_KP 0.25f
#define RADAR_ALIGN_ANGLE_KP 0.50f
#define RADAR_ALIGN_MAX_VX 4.0f
#define RADAR_ALIGN_MAX_W 4.0f
#define RADAR_ALIGN_MIN_VX 1.5f
#define RADAR_ALIGN_MIN_W 0.8f

/* Fallback when Maix still sends normal Vx/Vy/W line-follow commands. */
#define RADAR_ALIGN_CMD_X_DEADBAND_RAW 450
#define RADAR_ALIGN_CMD_W_DEADBAND_RAW 250
#define VISION_ALIGN_START_CMD 0xA1
#define VISION_ALIGN_STOP_CMD 0xA2
#define VISION_FIFTH_PIVOT_HOLD_CMD 0xB1
#define VISION_RADAR_RETRACK_CMD 0xC1
#define VISION_LINE_ALIGNED_CMD 0xC2
#define VISION_OBSTACLE_SCAN_CMD 0xC3
#define VISION_OBSTACLE_LEFT_CMD 0xC4
#define VISION_OBSTACLE_RIGHT_CMD 0xC5
#define VISION_FINAL_ROUTE_DONE_CMD 0xC6
#define VISION_RED_STOP_LORA_CMD 0xC7
#define RADAR_OBSTACLE_DEADBAND_M 0.15f
#define LORA_TEAM_NUMBER 29
#define LORA_TEAM_NAME "EGGY PARTY"
#define LORA_TARGET_ADDR_HIGH 0x00
#define LORA_TARGET_ADDR_LOW 0x01
#define LORA_TARGET_CHANNEL 0x0A
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static float clamp_float(float value, float min_value, float max_value) {
  if (value < min_value) {
    return min_value;
  }
  if (value > max_value) {
    return max_value;
  }
  return value;
}

static float apply_min_output(float value, float min_abs) {
  if (value > 0.0f && value < min_abs) {
    return min_abs;
  }
  if (value < 0.0f && value > -min_abs) {
    return -min_abs;
  }
  return value;
}

static uint8_t IsRadarAlignState(void) {
  return move_seq_state == SEQ_SPECIAL6_ALIGN_ANGLE ||
         move_seq_state == SEQ_SPECIAL6_ALIGN_CENTER ||
         move_seq_state == SEQ_SPECIAL6_ALIGN_SETTLE;
}

static uint8_t IsVisionTurnPulse(int vx_int, int vy_int, int w_int) {
  return vx_int == 0 && vy_int == 0 && (w_int == 7000 || w_int == -7000);
}

static void BeginPostFixedRouteTurnSuppress(void) {
  post_fixed_route_turn_suppress_until_ms =
      HAL_GetTick() + POST_FIXED_ROUTE_TURN_SUPPRESS_MS;
}

static uint8_t IsPostFixedRouteTurnSuppressActive(void) {
  return (int32_t)(HAL_GetTick() - post_fixed_route_turn_suppress_until_ms) < 0;
}

static float scale_vision_linear(int value) {
  float value_in = value / VISION_CMD_SCALE;
  return (value_in / 100.0f) * CHASSIS_MAX_LINEAR_SPEED;
}

static float scale_vision_angular(int value) {
  float value_in = value / VISION_CMD_SCALE;
  return (value_in / 100.0f) * CHASSIS_MAX_ANGULAR_SPEED;
}

static void SendVisionModeCmd(uint8_t cmd) {
  for (uint8_t i = 0; i < 3; i++) {
    HAL_UART_Transmit(&huart2, &cmd, 1, 10);
    HAL_Delay(10);
  }
}

static void RequestStopLoraMessage(void) {
  pending_lora_type = 2;
  pending_lora_time_ms = HAL_GetTick();

  uint8_t req[1] = {0x77};
  HAL_UART_Transmit(&huart2, req, 1, 10);
}

static void RadarAlign_Start(void) {
  radar_align_stable_count = 0;
  radar_align_start_ms = HAL_GetTick();
  radar_align_settle_start_ms = 0;
  radar_align_last_cmd_ms = radar_align_start_ms;
  Dcar_SendVel(0, 0, 0);
  SendVisionModeCmd(VISION_ALIGN_START_CMD);
  move_seq_state = SEQ_SPECIAL6_ALIGN_BACKUP;
}

static void RadarAlign_StartScan(void) {
  Dcar_SendVel(0, 0, 0);
  Radar_StartScan();
  move_seq_state = SEQ_SPECIAL6_SCANNING;
  SendVisionModeCmd(VISION_OBSTACLE_SCAN_CMD);
}

static void RadarAlign_RestartScan(void) {
  Dcar_SendVel(0, 0, 0);
  Radar_Reset();
  Radar_StartScan();
  move_seq_state = SEQ_SPECIAL6_SCANNING;
  SendVisionModeCmd(VISION_OBSTACLE_SCAN_CMD);
}

static void RadarAlign_BeginForwardPush(void) {
  radar_align_stable_count = 0;
  radar_align_start_ms = HAL_GetTick();
  radar_align_last_cmd_ms = radar_align_start_ms;
  Dcar_SendVel(0, 0, 0);
  SendVisionModeCmd(VISION_ALIGN_STOP_CMD);
  move_seq_state = SEQ_SPECIAL6_FORWARD_PUSH;
}

static void RadarAlign_UpdateFromTAlign(int x_err_px, int angle_err_cd) {
  uint32_t now = HAL_GetTick();
  radar_align_last_cmd_ms = now;

  if (move_seq_state == SEQ_SPECIAL6_ALIGN_BACKUP) {
    radar_align_stable_count = 0;
    radar_align_start_ms = now;
    move_seq_state = SEQ_SPECIAL6_ALIGN_ANGLE;
  }

  if (move_seq_state == SEQ_SPECIAL6_ALIGN_ANGLE) {
    if (abs(angle_err_cd) <= RADAR_ALIGN_ANGLE_DEADBAND_CD) {
      Dcar_SendVel(0, 0, 0);
      if (++radar_align_stable_count >= RADAR_ALIGN_STABLE_FRAMES) {
        radar_align_stable_count = 0;
        move_seq_state = SEQ_SPECIAL6_ALIGN_CENTER;
      }
    } else {
      float angle_deg = angle_err_cd / 100.0f;
      float w_cmd = clamp_float(angle_deg * RADAR_ALIGN_ANGLE_KP,
                                -RADAR_ALIGN_MAX_W, RADAR_ALIGN_MAX_W);
      w_cmd = apply_min_output(w_cmd, RADAR_ALIGN_MIN_W);
      radar_align_stable_count = 0;
      Dcar_SendVel(0, 0, w_cmd);
    }
  } else if (move_seq_state == SEQ_SPECIAL6_ALIGN_CENTER) {
    if (abs(x_err_px) <= RADAR_ALIGN_X_DEADBAND_PX) {
      Dcar_SendVel(0, 0, 0);
      if (++radar_align_stable_count >= RADAR_ALIGN_STABLE_FRAMES) {
        radar_align_stable_count = 0;
        radar_align_settle_start_ms = now;
        move_seq_state = SEQ_SPECIAL6_ALIGN_SETTLE;
      }
    } else {
      float vx_cmd = clamp_float(x_err_px * RADAR_ALIGN_X_KP,
                                 -RADAR_ALIGN_MAX_VX, RADAR_ALIGN_MAX_VX);
      vx_cmd = apply_min_output(vx_cmd, RADAR_ALIGN_MIN_VX);
      radar_align_stable_count = 0;
      Dcar_SendVel(vx_cmd, 0, 0);
    }
  }
}

static void RadarAlign_UpdateFromVisionCmd(int vx_int, int w_int) {
  uint32_t now = HAL_GetTick();
  radar_align_last_cmd_ms = now;

  if (move_seq_state == SEQ_SPECIAL6_ALIGN_ANGLE) {
    if (abs(w_int) <= RADAR_ALIGN_CMD_W_DEADBAND_RAW) {
      Dcar_SendVel(0, 0, 0);
      if (++radar_align_stable_count >= RADAR_ALIGN_STABLE_FRAMES) {
        radar_align_stable_count = 0;
        move_seq_state = SEQ_SPECIAL6_ALIGN_CENTER;
      }
    } else {
      float w_percent = w_int / VISION_CMD_SCALE;
      float w_cmd = clamp_float((w_percent / 100.0f) * CHASSIS_MAX_ANGULAR_SPEED,
                                -RADAR_ALIGN_MAX_W, RADAR_ALIGN_MAX_W);
      w_cmd = apply_min_output(w_cmd, RADAR_ALIGN_MIN_W);
      radar_align_stable_count = 0;
      Dcar_SendVel(0, 0, w_cmd);
    }
  } else if (move_seq_state == SEQ_SPECIAL6_ALIGN_CENTER) {
    if (abs(vx_int) <= RADAR_ALIGN_CMD_X_DEADBAND_RAW) {
      Dcar_SendVel(0, 0, 0);
      if (++radar_align_stable_count >= RADAR_ALIGN_STABLE_FRAMES) {
        radar_align_stable_count = 0;
        radar_align_settle_start_ms = now;
        move_seq_state = SEQ_SPECIAL6_ALIGN_SETTLE;
      }
    } else {
      float vx_percent = vx_int / VISION_CMD_SCALE;
      float vx_cmd = clamp_float((vx_percent / 100.0f) * CHASSIS_MAX_LINEAR_SPEED,
                                 -RADAR_ALIGN_MAX_VX, RADAR_ALIGN_MAX_VX);
      vx_cmd = apply_min_output(vx_cmd, RADAR_ALIGN_MIN_VX);
      radar_align_stable_count = 0;
      Dcar_SendVel(vx_cmd, 0, 0);
    }
  }
}

static void RadarAlign_UpdateTick(void) {
  if (!IsRadarAlignState() && move_seq_state != SEQ_SPECIAL6_ALIGN_BACKUP &&
      move_seq_state != SEQ_SPECIAL6_FORWARD_PUSH) {
    return;
  }

  uint32_t now = HAL_GetTick();
  if (move_seq_state == SEQ_SPECIAL6_FORWARD_PUSH &&
      now - radar_align_start_ms >= RADAR_ALIGN_FORWARD_TIMEOUT_MS) {
    RadarAlign_StartScan();
    return;
  }

  if (now - radar_align_start_ms >= RADAR_ALIGN_TIMEOUT_MS) {
    if (move_seq_state == SEQ_SPECIAL6_ALIGN_BACKUP) {
      radar_align_start_ms = now;
      radar_align_last_cmd_ms = now;
      move_seq_state = SEQ_SPECIAL6_ALIGN_ANGLE;
    } else {
      RadarAlign_BeginForwardPush();
    }
    return;
  }

  if (move_seq_state == SEQ_SPECIAL6_ALIGN_SETTLE) {
    Dcar_SendVel(0, 0, 0);
    if (now - radar_align_settle_start_ms >= RADAR_ALIGN_SETTLE_MS) {
      RadarAlign_BeginForwardPush();
    }
    return;
  }

  if (now - radar_align_last_cmd_ms >= RADAR_ALIGN_CMD_LOST_MS) {
    Dcar_SendVel(0, 0, 0);
    radar_align_last_cmd_ms = now;
  }
}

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
    RadarAlign_UpdateTick();

    if (red_stop_lora_ready) {
      red_stop_lora_ready = 0;
      RequestStopLoraMessage();
      Dcar_SendVel(0, 0, 0);
    }

    if (move_seq_state == SEQ_SPECIAL6_WAIT_LINE_ALIGN && line_aligned_ready) {
      line_aligned_ready = 0;
      Dcar_SendVel(0, 0, 0);
      Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
      move_seq_state = SEQ_SPECIAL6_COMMON_FORWARD;
      motion_done = 0;
    }

    if ((Radar_GetScanState() == RADAR_SCAN_IDLE ||
         Radar_GetScanState() == RADAR_SCAN_DONE) &&
        uart2_line_complete) {
      if (strncmp((char *)uart2_rx_buf, "TIME:", 5) == 0) {
        if (pending_lora_type > 0) {
          char lora_msg[80];
          uint8_t lora_frame[83];
          const uint8_t lora_header[3] = {LORA_TARGET_ADDR_HIGH,
                                          LORA_TARGET_ADDR_LOW,
                                          LORA_TARGET_CHANNEL};
          char time_hms[9] = "00:00:00";
          char *time_text = (char *)uart2_rx_buf + 5;
          uint32_t elapsed_ms = (has_cam_started && (pending_lora_time_ms >= cam_start_time_ms)) ? (pending_lora_time_ms - cam_start_time_ms) : 0;
          uint32_t run_time = elapsed_ms / 1000;
          uint32_t mins = run_time / 60;
          uint32_t secs = run_time % 60;

          if (strlen(time_text) >= 19) {
            memcpy(time_hms, time_text + 11, 8);
            time_hms[8] = '\0';
          }

          int msg_len = snprintf(lora_msg, sizeof(lora_msg),
                                 "%s, Team%d: %s, Duration: %lu:%02lu\r\n",
                                 time_hms, LORA_TEAM_NUMBER, LORA_TEAM_NAME,
                                 (unsigned long)mins,
                                 (unsigned long)secs);
          if (msg_len < 0) {
            msg_len = 0;
          } else if ((size_t)msg_len >= sizeof(lora_msg)) {
            msg_len = sizeof(lora_msg) - 1;
          }

          memcpy(lora_frame, lora_header, sizeof(lora_header));
          memcpy(lora_frame + sizeof(lora_header), lora_msg, (size_t)msg_len);

          extern UART_HandleTypeDef huart4;
          uint16_t lora_frame_len =
              (uint16_t)(sizeof(lora_header) + (size_t)msg_len);
          HAL_UART_Transmit(&huart4, lora_frame, lora_frame_len, 100);
          HAL_Delay(100);
          HAL_UART_Transmit(&huart4, lora_frame, lora_frame_len, 100);
          pending_lora_type = 0;
        }
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP2 ||
                 move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP2) {
        int vx_int, vy_int, w_int;

        if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int,
                   &vy_int, &w_int) == 3) {
          if (vx_int == 0 && vy_int == 0 && w_int == 9999) {
            RequestStopLoraMessage();
            Dcar_SendVel(0, 0, 0);
          } else if (IsVisionTurnPulse(vx_int, vy_int, w_int) &&
                     IsPostFixedRouteTurnSuppressActive()) {
            Dcar_SendVel(0, 0, 0);
          } else if (IsVisionTurnPulse(vx_int, vy_int, w_int)) {
            Dcar_SendVel(0, 0, 0);
            if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP2) {
              Dcar_SendPos(-0.6f, 0.0f, 0.0f, 20.0f);
              move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP3;
            } else {
              Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
              move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP3;
            }
            motion_done = 0;
          } else if (!IsPostFixedRouteTurnSuppressActive() || vy_int != 0) {
            float vx_in = vx_int / VISION_CMD_SCALE;
            float vy_in = vy_int / VISION_CMD_SCALE;
            float w_in = w_int / VISION_CMD_SCALE;

            if (vy_in > OBSTACLE_ROUTE_VY_LIMIT) {
              vy_in = OBSTACLE_ROUTE_VY_LIMIT;
            }

            Dcar_SendVel((vx_in / 100.0f) * CHASSIS_MAX_LINEAR_SPEED,
                         (vy_in / 100.0f) * CHASSIS_MAX_LINEAR_SPEED,
                         (w_in / 100.0f) * CHASSIS_MAX_ANGULAR_SPEED);
          } else {
            Dcar_SendVel(0, 0, 0);
          }
        }
      } else if (move_seq_state == SEQ_SPECIAL6_WAIT_LINE_ALIGN) {
        int vx_int, vy_int, w_int;

        if (strncmp((char *)uart2_rx_buf, "LINE:ALIGNED", 12) == 0) {
          line_aligned_ready = 0;
          Dcar_SendVel(0, 0, 0);
          Dcar_SendPos(0.0f, 0.7f, 0.0f, 20.0f);
          move_seq_state = SEQ_SPECIAL6_COMMON_FORWARD;
          motion_done = 0;
        } else if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int,
                          &vy_int, &w_int) == 3) {
          if (vx_int == 0 && vy_int == 0 && w_int == 9999) {
            RequestStopLoraMessage();
            Dcar_SendVel(0, 0, 0);
          } else if (IsVisionTurnPulse(vx_int, vy_int, w_int) &&
                     IsPostFixedRouteTurnSuppressActive()) {
            Dcar_SendVel(0, 0, 0);
          } else if (!IsPostFixedRouteTurnSuppressActive() || vy_int != 0) {
            Dcar_SendVel(scale_vision_linear(vx_int), scale_vision_linear(vy_int),
                         scale_vision_angular(w_int));
          } else {
            Dcar_SendVel(0, 0, 0);
          }
        }
      } else if (move_seq_state == SEQ_SPECIAL6_ALIGN_BACKUP ||
                 move_seq_state == SEQ_SPECIAL6_FORWARD_PUSH) {
        int align_x, align_angle;
        int vx_int, vy_int, w_int;

        if (move_seq_state == SEQ_SPECIAL6_FORWARD_PUSH &&
            strncmp((char *)uart2_rx_buf, "TALIGN:DONE", 11) == 0) {
          RadarAlign_StartScan();
        } else if (sscanf((char *)uart2_rx_buf, "TALIGN:X:%d A:%d", &align_x,
                          &align_angle) == 2) {
          RadarAlign_UpdateFromTAlign(align_x, align_angle);
        } else if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int,
                          &vy_int, &w_int) == 3) {
          if (vx_int == 0 && vy_int == 0 && w_int == 9999) {
            RequestStopLoraMessage();
            Dcar_SendVel(0, 0, 0);
          } else {
            radar_align_last_cmd_ms = HAL_GetTick();
            Dcar_SendVel(scale_vision_linear(vx_int), scale_vision_linear(vy_int),
                         scale_vision_angular(w_int));
          }
        } else if (strncmp((char *)uart2_rx_buf, "TALIGN:LOST", 11) == 0) {
          Dcar_SendVel(0, 0, 0);
        }
      } else if (IsRadarAlignState()) {
        int align_x, align_angle;
        int vx_int, vy_int, w_int;

        if (sscanf((char *)uart2_rx_buf, "TALIGN:X:%d A:%d", &align_x,
                   &align_angle) == 2) {
          RadarAlign_UpdateFromTAlign(align_x, align_angle);
        } else if (sscanf((char *)uart2_rx_buf, "Vx:%d Vy:%d W:%d", &vx_int,
                          &vy_int, &w_int) == 3) {
          if (vx_int == 0 && vy_int == 0 && w_int == 9999) {
            RequestStopLoraMessage();
            Dcar_SendVel(0, 0, 0);
          } else if (!(vx_int == 0 && vy_int == 0 &&
                       (w_int == 7000 || w_int == -7000))) {
            RadarAlign_UpdateFromVisionCmd(vx_int, w_int);
          }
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

          if (post_special1_vy_limit_active && map_type == 1 &&
              IsVisionTurnPulse(vx_int, vy_int, w_int)) {
            w_int = -7000;
          } else if (post_special1_vy_limit_active && map_type == 2 &&
                     IsVisionTurnPulse(vx_int, vy_int, w_int)) {
            w_int = 7000;
          }

          if (IsVisionTurnPulse(vx_int, vy_int, w_int) &&
              IsPostFixedRouteTurnSuppressActive()) {
            w_int = 0;
          }

          if (IsVisionTurnPulse(vx_int, vy_int, w_int)) {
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
                post_special1_vy_limit_active = 0;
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

              if (corner_count == 5) {
                SendVisionModeCmd(VISION_FIFTH_PIVOT_HOLD_CMD);
              }

              if (corner_count == 6) {
                RadarAlign_Start();
              }
            }
          } else if (vx_int == 0 && vy_int == 0 && w_int == 9999) {
            // --- 红框紧急停车特殊脉冲 ---
            RequestStopLoraMessage();
            
            // 抹除 9999 参数避免失控，底层自然执行停车
            w_int = 0;
            blind_turn_release_count = 0;
          } else if (was_blind_turning) {
            uint8_t stable_forward_cmd = 0;
            if (corner_count >= 5) {
              stable_forward_cmd = (vy_int >= BLIND_TURN_RELEASE_VY_MIN_RAW);
            } else {
              stable_forward_cmd =
                  (vy_int >= BLIND_TURN_RELEASE_VY_MIN_RAW) &&
                  (abs(w_int) <= BLIND_TURN_RELEASE_W_MAX_RAW);
            }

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
              
              if (post_special1_vy_limit_active && vy_in > SECOND_TO_THIRD_CORNER_VY_LIMIT) {
                vy_in = SECOND_TO_THIRD_CORNER_VY_LIMIT;
              }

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
          SendVisionModeCmd(VISION_OBSTACLE_RIGHT_CMD);
          move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP1;
          motion_done = 0;
        } else {
          Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
          SendVisionModeCmd(VISION_OBSTACLE_LEFT_CMD);
          move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP1;
          motion_done = 0;
        }
      } else {
        float left_dist = Radar_GetLeftDist();
        float right_dist = Radar_GetRightDist();
        if (left_dist + RADAR_OBSTACLE_DEADBAND_M < right_dist) {
          Dcar_SendPos(0.6f, 0.0f, 0.0f, 20.0f);
          SendVisionModeCmd(VISION_OBSTACLE_LEFT_CMD);
          move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP1;
          motion_done = 0;
        } else if (right_dist + RADAR_OBSTACLE_DEADBAND_M < left_dist) {
          Dcar_SendPos(-0.6f, 0.0f, 0.0f, 20.0f);
          SendVisionModeCmd(VISION_OBSTACLE_RIGHT_CMD);
          move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP1;
          motion_done = 0;
        } else {
          RadarAlign_RestartScan();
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
        BeginPostFixedRouteTurnSuppress();
        post_special1_vy_limit_active = 1;
        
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
        BeginPostFixedRouteTurnSuppress();
      } else if (move_seq_state == SEQ_SPECIAL_ARC) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        BeginPostFixedRouteTurnSuppress();
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_RIGHT) {
        Dcar_SendPos(0.0f, 1.45f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_FORWARD;
      } else if (move_seq_state == SEQ_SPECIAL2_FORWARD) {
        float dx = (map_type == 2) ? 0.22f : -0.22f; // 地图二向右(+)，地图一向左(-)
        Dcar_SendPos(dx, 0.0f, 0.0f, 20.0f);
        move_seq_state = SEQ_SPECIAL2_STRAFE_LEFT;
      } else if (move_seq_state == SEQ_SPECIAL2_STRAFE_LEFT) {
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        BeginPostFixedRouteTurnSuppress();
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
        BeginPostFixedRouteTurnSuppress();
        speed_limit_active = 1; // 完成第四个弯的所有固定动作，开启限速保护
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP1) {
        Dcar_SendVel(0, 0, 0);
        BeginPostFixedRouteTurnSuppress();
        move_seq_state = SEQ_SPECIAL6_ROUTE_A_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP2) {
        motion_done = 0;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_A_STEP3) {
        Dcar_SendVel(0, 0, 0);
        BeginPostFixedRouteTurnSuppress();
        SendVisionModeCmd(VISION_RADAR_RETRACK_CMD);
        move_seq_state = SEQ_SPECIAL6_WAIT_LINE_ALIGN;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP1) {
        Dcar_SendVel(0, 0, 0);
        BeginPostFixedRouteTurnSuppress();
        move_seq_state = SEQ_SPECIAL6_ROUTE_B_STEP2;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP2) {
        motion_done = 0;
      } else if (move_seq_state == SEQ_SPECIAL6_ROUTE_B_STEP3) {
        Dcar_SendVel(0, 0, 0);
        BeginPostFixedRouteTurnSuppress();
        SendVisionModeCmd(VISION_RADAR_RETRACK_CMD);
        move_seq_state = SEQ_SPECIAL6_WAIT_LINE_ALIGN;
      } else if (move_seq_state == SEQ_SPECIAL6_COMMON_FORWARD) {
        float angle = (map_type == 2) ? 180.0f : -180.0f; // 地图二右转圆弧(+)，地图一左转圆弧(-)
        Dcar_SendArc(0.08f, angle, 10.0f);
        move_seq_state = SEQ_SPECIAL6_COMMON_ARC;
      } else if (move_seq_state == SEQ_SPECIAL6_COMMON_ARC) {
        SendVisionModeCmd(VISION_FINAL_ROUTE_DONE_CMD);
        move_seq_state = SEQ_IDLE;
        stop_cmd_count = 0;
        BeginPostFixedRouteTurnSuppress();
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
    if (uart2_rx_byte == VISION_LINE_ALIGNED_CMD) {
      line_aligned_ready = 1;
      uart2_rx_idx = 0;
    } else if (uart2_rx_byte == VISION_RED_STOP_LORA_CMD) {
      red_stop_lora_ready = 1;
      uart2_rx_idx = 0;
    } else if (uart2_rx_byte == '\n' || uart2_rx_byte == '\r') {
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
