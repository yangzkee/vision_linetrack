#ifndef RADAR_OBSTACLE_H
#define RADAR_OBSTACLE_H

#include "main.h"
#include <stdint.h>
#include <stddef.h>

/**
 * @brief 雷达判断结果
 */
typedef enum {
    RADAR_ST_IDLE,      // 空闲
    RADAR_ST_SAMPLING,  // 采样中
    RADAR_ST_POS_MAJOR, // 正数多（障碍物在某侧）
    RADAR_ST_NEG_MAJOR  // 负数多或相等
} RadarStatus_t;

/**
 * @brief 开启一轮雷达角度检测
 */
void Radar_StartSession(void);

/**
 * @brief 循环处理逻辑，应在主循环中调用
 * @param distance 雷达当前的距离信息
 * @param angle 雷达当前的角度信息
 * @param data_ready 雷达数据是否就绪的标志指针（处理后会重置为0）
 * @return RadarStatus_t 当前检测状态
 */
RadarStatus_t Radar_Update(float distance, float angle, volatile uint8_t *data_ready);

#endif /* RADAR_OBSTACLE_H */
