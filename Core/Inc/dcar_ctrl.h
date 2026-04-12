#ifndef __DCAR_CTRL_H
#define __DCAR_CTRL_H

#include "main.h"

/**
 * @brief 自适应位移 (Adaptive Displacement)
 * @param p_x X坐标 (m)
 * @param p_y Y坐标 (m)
 * @param p_z Z坐标/航向 (m 或 rad，取决于协议理解，按Python逻辑处理)
 * @param max_spd 最大速度 (cm/s 或 0-100 这里的单位与Python一致)
 */
void Dcar_SendPos(float p_x, float p_y, float p_z, float max_spd);

/**
 * @brief 旋转 (Rotation)
 * @param r_x X轴分量 (通常为0)
 * @param r_y Y轴分量 (通常为0)
 * @param r_z 旋转角度 (度)
 * @param r_max 最大旋转速度
 */
void Dcar_SendRot(float r_x, float r_y, float r_z, float r_max);

/**
 * @brief 匀速运动 (Velocity Motion)
 * @param V_x X轴速度 (cm/s)
 * @param V_y Y轴速度 (cm/s)
 * @param V_z 旋转角度 (度)
 */
void Dcar_SendVel(float V_x, float V_y, float V_z);

/**
 * @brief 圆弧轨迹指令 (Arc Displacement)
 * @param radius 半径 (m)
 * @param angle 角度 (度)，正=左转，负=右转
 * @param speed 速度 (m/s)，负=后退
 */
void Dcar_SendArc(float radius, float angle, float speed);

/**
 * @brief 请求单次 ODOM 数据
 * @param freq 请求频率参数 (Hz)
 */
void Dcar_RequestOdomSingle(uint8_t freq);

/**
 * @brief 请求持续推送 ODOM 数据
 * @param freq 推送频率 (Hz)
 */
void Dcar_RequestOdomContinuous(uint8_t freq);

#endif /* __DCAR_CTRL_H */
