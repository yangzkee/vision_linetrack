#include "radar_obstacle.h"
#include "dcar_ctrl.h"
#include <string.h>

/* --- 全局共享外部变量 (引用main.c中定义的UART状态) --- */
extern volatile uint8_t motion_done;
extern float radar_distance;
extern float radar_angle;
extern volatile uint8_t radar_data_ready;
extern volatile uint8_t radar_parsing_enabled;

/* --- 本地/内部状态变量 --- */
static RadarScanState_t radar_scan_state = RADAR_SCAN_IDLE;
static float left_median_dist = 0.0f;
static float right_median_dist = 0.0f;
static uint8_t left_zero_count = 0;
static uint8_t right_zero_count = 0;
static float radar_samples[10];
static uint8_t sample_count = 0;
static uint32_t delay_start_tick = 0;
static uint32_t last_blink_tick = 0;

/* --- 内部私有排序函数 --- */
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

/**
 * @brief 启动扫描流程
 */
void Radar_StartScan(void) {
  if (radar_scan_state == RADAR_SCAN_IDLE) {
    left_zero_count = 0;
    right_zero_count = 0;
    left_median_dist = 0.0f;
    right_median_dist = 0.0f;
    radar_scan_state = RADAR_SCAN_TURN_LEFT_45;
  }
}

/**
 * @brief 恢复空闲状态
 */
void Radar_Reset(void) {
  radar_scan_state = RADAR_SCAN_IDLE;
  left_zero_count = 0;
  right_zero_count = 0;
}

/**
 * @brief 供外部获取当前状态
 */
RadarScanState_t Radar_GetScanState(void) { return radar_scan_state; }

/**
 * @brief 获取探测结果
 */
float Radar_GetLeftDist(void) { return left_median_dist; }
float Radar_GetRightDist(void) { return right_median_dist; }
uint8_t Radar_GetLeftZeroCount(void) { return left_zero_count; }
uint8_t Radar_GetRightZeroCount(void) { return right_zero_count; }

/**
 * @brief 状态机执行逻辑 (应在while(1)中持续轮询)
 */
void Radar_UpdateObstacleScan(void) {
  if (radar_scan_state == RADAR_SCAN_IDLE)
    return;

  // 1. 发起左转指令
  if (radar_scan_state == RADAR_SCAN_TURN_LEFT_45) {
    Dcar_SendRot(0.0f, 0.0f, -45.0f, 20.0f);
    motion_done = 0;
    delay_start_tick = HAL_GetTick(); // 新增：记录启动瞬间
    radar_scan_state = RADAR_SCAN_WAIT_LEFT_DONE;
  }
  // 2. 等待左转停稳
  else if (radar_scan_state == RADAR_SCAN_WAIT_LEFT_DONE) {
    /* 强制多等 300ms 忽略启动时刻的反馈，确保捕捉到真正的“左转已完成”信号，加 3000ms 超时保护 */
    if ((motion_done && (HAL_GetTick() - delay_start_tick >= 300)) || 
        (HAL_GetTick() - delay_start_tick >= 3000)) {
      motion_done = 0;
      delay_start_tick = HAL_GetTick();
      radar_scan_state = RADAR_SCAN_DELAY_LEFT;
    }
  }
  // 3. 静止 0.5s 避开震动
  else if (radar_scan_state == RADAR_SCAN_DELAY_LEFT) {
    if (HAL_GetTick() - delay_start_tick >= 500) {
      radar_parsing_enabled = 1; // 开启串口解析
      sample_count = 0;
      radar_scan_state = RADAR_SCAN_SAMPLING_LEFT;
    }
  }
  // 4. 左侧采样中位数滤波
  else if (radar_scan_state == RADAR_SCAN_SAMPLING_LEFT) {
    if (radar_data_ready) {
      radar_data_ready = 0;
      if (radar_distance == 0.0f) {
        left_zero_count++;
        if (left_zero_count >= 10) {
          left_median_dist = 5.0f; // 10次都是0，视为前方无障碍
          radar_parsing_enabled = 0;
          radar_scan_state = RADAR_SCAN_TURN_RIGHT_90;
        }
      } else {
        radar_samples[sample_count++] = radar_distance;
        if (sample_count >= 10) {
          bubble_sort(radar_samples, 10);
          left_median_dist = (radar_samples[4] + radar_samples[5]) / 2.0f;
          radar_parsing_enabled = 0; // 采样完关闭解析
          radar_scan_state = RADAR_SCAN_TURN_RIGHT_90;
        }
      }
    }
  }
  // 5. 发起右转指令 (目标+45)
  else if (radar_scan_state == RADAR_SCAN_TURN_RIGHT_90) {
    Dcar_SendRot(0.0f, 0.0f, 90.0f, 20.0f);
    motion_done = 0;
    delay_start_tick = HAL_GetTick(); // 新增：记录右转启动瞬间
    radar_scan_state = RADAR_SCAN_WAIT_RIGHT_DONE;
  }
  // 6. 等待右转停稳
  else if (radar_scan_state == RADAR_SCAN_WAIT_RIGHT_DONE) {
    /* 强制等待 300ms 忽略启动反馈，加 3000ms 超时保护 */
    if ((motion_done && (HAL_GetTick() - delay_start_tick >= 300)) || 
        (HAL_GetTick() - delay_start_tick >= 3000)) {
      motion_done = 0;
      delay_start_tick = HAL_GetTick();
      radar_scan_state = RADAR_SCAN_DELAY_RIGHT;
    }
  }
  // 7. 静止 0.5s
  else if (radar_scan_state == RADAR_SCAN_DELAY_RIGHT) {
    if (HAL_GetTick() - delay_start_tick >= 500) {
      radar_parsing_enabled = 1;
      sample_count = 0;
      radar_scan_state = RADAR_SCAN_SAMPLING_RIGHT;
    }
  }
  // 8. 右侧采样中位数滤波
  else if (radar_scan_state == RADAR_SCAN_SAMPLING_RIGHT) {
    if (radar_data_ready) {
      radar_data_ready = 0;
      if (radar_distance == 0.0f) {
        right_zero_count++;
        if (right_zero_count >= 10) {
          right_median_dist = 5.0f; // 10次都是0，视为前方无障碍
          radar_parsing_enabled = 0;
          radar_scan_state = RADAR_SCAN_TURN_BACK_45;
        }
      } else {
        radar_samples[sample_count++] = radar_distance;
        if (sample_count >= 10) {
          bubble_sort(radar_samples, 10);
          right_median_dist = (radar_samples[4] + radar_samples[5]) / 2.0f;
          radar_parsing_enabled = 0;
          radar_scan_state = RADAR_SCAN_TURN_BACK_45;
        }
      }
    }
  }
  // 9. 回到正前方位置
  else if (radar_scan_state == RADAR_SCAN_TURN_BACK_45) {
    Dcar_SendRot(0.0f, 0.0f, -45.0f, 20.0f);
    motion_done = 0;
    delay_start_tick = HAL_GetTick(); // 新增：记录回正启动瞬间
    radar_scan_state = RADAR_SCAN_COMPARE;
  }
  // 10. 确认复位结束并给出反馈
  else if (radar_scan_state == RADAR_SCAN_COMPARE) {
    /* 强制等待 300ms 忽略启动反馈，确保真正回正完成后再跳转到 DONE，加 3000ms 超时保护 */
    if ((motion_done && (HAL_GetTick() - delay_start_tick >= 300)) || 
        (HAL_GetTick() - delay_start_tick >= 3000)) {
      motion_done = 0;
      radar_scan_state = RADAR_SCAN_DONE;
    }
  }
  // 11. 完成扫描，处理闪烁反馈 (如果左侧空间更大)
  else if (radar_scan_state == RADAR_SCAN_DONE) {
    if (left_median_dist >= right_median_dist) {
      if (HAL_GetTick() - last_blink_tick >= 1000) {
        // HAL_GPIO_TogglePin(LED0_GPIO_Port, LED0_Pin); // 已根据用户要求禁用扫描结果灯
        last_blink_tick = HAL_GetTick();
      }
    }
    // 任务结束，保持这个状态或返回 IDLE ...
  }
}
