#include "radar_obstacle.h"

// 引用外部状态标志位
extern volatile uint8_t radar_parsing_enabled;

// 本地内部状态
static RadarStatus_t current_status = RADAR_ST_IDLE;
static int8_t pos_cnt = 0;
static int8_t neg_cnt = 0;
static uint8_t sample_cnt = 0;

void Radar_StartSession(void) {
  pos_cnt = 0;
  neg_cnt = 0;
  sample_cnt = 0;
  radar_parsing_enabled = 1;
  current_status = RADAR_ST_SAMPLING;
}

RadarStatus_t Radar_Update(float distance, float angle, volatile uint8_t *data_ready) {
  if (current_status != RADAR_ST_SAMPLING) {
    return current_status;
  }

  if (data_ready != NULL && *data_ready) {
    *data_ready = 0;
    
    // 排除无效数据 (0,0)
    if (distance != 0.0f || angle != 0.0f) {
      if (angle > 0.0f) {
        pos_cnt++;
      } else if (angle < 0.0f) {
        neg_cnt++;
      }
      sample_cnt++;
      
      if (sample_cnt >= 10) {
        radar_parsing_enabled = 0;
        if (pos_cnt > neg_cnt) {
          current_status = RADAR_ST_POS_MAJOR;
        } else {
          current_status = RADAR_ST_NEG_MAJOR;
        }
      }
    }
  }
  
  return current_status;
}
