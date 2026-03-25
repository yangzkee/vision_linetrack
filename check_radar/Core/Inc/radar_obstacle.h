#ifndef __RADAR_OBSTACLE_H
#define __RADAR_OBSTACLE_H

#include "main.h"

/* 扫描状态枚举 */
typedef enum {
  RADAR_SCAN_IDLE,
  RADAR_SCAN_TURN_LEFT_45,
  RADAR_SCAN_WAIT_LEFT_DONE,
  RADAR_SCAN_DELAY_LEFT,
  RADAR_SCAN_SAMPLING_LEFT,
  RADAR_SCAN_TURN_RIGHT_90,
  RADAR_SCAN_WAIT_RIGHT_DONE,
  RADAR_SCAN_DELAY_RIGHT,
  RADAR_SCAN_SAMPLING_RIGHT,
  RADAR_SCAN_TURN_BACK_45,
  RADAR_SCAN_COMPARE,
  RADAR_SCAN_DONE
} RadarScanState_t;

/* 对外接口声明 */
void Radar_StartScan(void);
void Radar_UpdateObstacleScan(void);
RadarScanState_t Radar_GetScanState(void);

/* 获取扫描结果的距离数据 */
float Radar_GetLeftDist(void);
float Radar_GetRightDist(void);
uint8_t Radar_GetLeftZeroCount(void);
uint8_t Radar_GetRightZeroCount(void);
void Radar_Reset(void);

#endif /* __RADAR_OBSTACLE_H */
