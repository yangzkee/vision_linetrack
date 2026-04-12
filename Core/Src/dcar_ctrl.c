#include "dcar_ctrl.h"
#include <string.h>

/* USART1 handle, declared in main.c */
extern UART_HandleTypeDef huart1;

/* Protocol Constants */
#define FRAME_HEADER 0xDF
#define FRAME_TAIL   0xFD
#define ROBOT_ID     0x01
#define PC_ID        0x97

/* Command Codes */
#define CMD_MOTION_BASE       0x02
#define SUB_CMD_VEL_MOTION    0x67
#define SUB_CMD_ADAPTIVE_DISP  0x65
#define SUB_CMD_ROTATION       0x66
#define SUB_CMD_ARC_DISP       0x63
#define SUB_CMD_NO_HEAD_LINE   0x62

/* Data Access Commands */
#define CMD_DATA_ACCESS       0x04
#define SUB_CMD_ODOM_DATA1    0x80

/* ODOM Access Types */
#define ODOM_ACCESS_CONTINUOUS 0x01
#define ODOM_ACCESS_SINGLE     0x02

/* Scale Factors (Matching dcar_arc.py) */
/* SCALE_POSITION originally 10000, corrected to 23810 to fix distance discrepancy */
#define SCALE_POSITION          23810.0f
#define SCALE_ROTATION          10000.0f
#define SCALE_VELOCITY          100.0f
#define SCALE_VELOCITY_SENDVEL  38.0f
#define SCALE_ANGULAR_SENDVEL   100.0f
#define SCALE_ANGLE             100.0f

/**
 * @brief Calculate and add 16-bit checksum to the frame
 * @param data Frame buffer
 * @param data_len Length of the data block excluding header, IDs, cmd, len, tail, and checksum
 */
static void _add_checksum(uint8_t* data, uint8_t data_len) {
    /* checksum_len in Python = data_len + 7 */
    /* Header(1) + RobotID(1) + PCID(1) + CmdA(1) + CmdB(1) + Len(1) + Data(data_len) + Tail(1) */
    uint16_t total = 0;
    uint8_t total_len = data_len + 7;
    for (uint8_t i = 0; i < total_len; i++) {
        total += data[i];
    }
    /* Append low byte then high byte */
    data[total_len] = total & 0xFF;
    data[total_len + 1] = (total >> 8) & 0xFF;
}

/**
 * @brief Send frame over UART1
 */
static void _send_frame(uint8_t* frame, uint8_t total_len) {
    HAL_UART_Transmit(&huart1, frame, total_len, 100);
}

void Dcar_SendPos(float p_x, float p_y, float p_z, float max_spd) {
    if (max_spd <= 0 || max_spd > 100) return;
    
    int32_t posx = (int32_t)(p_x * SCALE_POSITION);
    int32_t posy = (int32_t)(p_y * SCALE_POSITION);
    int32_t posz = (int32_t)(p_z * SCALE_POSITION);
    int16_t spd = (int16_t)(max_spd * SCALE_VELOCITY);
    
    /* Frame: Header(5) + Len(1) + Data(14) + Tail(1) + Checksum(2) = 23 bytes */
    uint8_t frame[23]; 
    frame[0] = FRAME_HEADER;
    frame[1] = ROBOT_ID;
    frame[2] = PC_ID;
    frame[3] = CMD_MOTION_BASE;
    frame[4] = SUB_CMD_ADAPTIVE_DISP;
    frame[5] = 14;
    
    memcpy(&frame[6], &posx, 4);
    memcpy(&frame[10], &posy, 4);
    memcpy(&frame[14], &posz, 4);
    memcpy(&frame[18], &spd, 2);
    
    frame[20] = FRAME_TAIL;
    _add_checksum(frame, 14);
    _send_frame(frame, 23);
}

void Dcar_SendRot(float r_x, float r_y, float r_z, float r_max) {
    if (r_max <= 0 || r_max > 100) return;
    
    int16_t rotx = (int16_t)(r_x * SCALE_ANGLE);
    int16_t roty = (int16_t)(r_y * SCALE_ANGLE);
    int32_t rotz = (int32_t)(r_z * SCALE_ROTATION);
    int16_t rotspd = (int16_t)(r_max * SCALE_VELOCITY);

    /* Frame: Header(5) + Len(1) + Data(10) + Tail(1) + Checksum(2) = 19 bytes */
    uint8_t frame[19];
    frame[0] = FRAME_HEADER;
    frame[1] = ROBOT_ID;
    frame[2] = PC_ID;
    frame[3] = CMD_MOTION_BASE;
    frame[4] = SUB_CMD_ROTATION;
    frame[5] = 0x0A;
    
    memcpy(&frame[6], &rotx, 2);
    memcpy(&frame[8], &roty, 2);
    memcpy(&frame[10], &rotz, 4);
    memcpy(&frame[14], &rotspd, 2);
    
    frame[16] = FRAME_TAIL;
    _add_checksum(frame, 0x0A);
    _send_frame(frame, 19);
}

void Dcar_SendVel(float V_x, float V_y, float V_z) {
    int16_t vx = (int16_t)(V_x * SCALE_VELOCITY_SENDVEL);
    int16_t vy = (int16_t)(V_y * SCALE_VELOCITY_SENDVEL);
    int16_t vz = (int16_t)(V_z * SCALE_ANGULAR_SENDVEL);

    /* Frame: Header(5) + Len(1) + Data(6) + Tail(1) + Checksum(2) = 15 bytes */
    uint8_t frame[15];
    frame[0] = FRAME_HEADER;
    frame[1] = ROBOT_ID;
    frame[2] = PC_ID;
    frame[3] = CMD_MOTION_BASE;
    frame[4] = SUB_CMD_VEL_MOTION;
    frame[5] = 0x06;
    
    memcpy(&frame[6], &vx, 2);
    memcpy(&frame[8], &vy, 2);
    memcpy(&frame[10], &vz, 2);
    
    frame[12] = FRAME_TAIL;
    _add_checksum(frame, 0x06);
    _send_frame(frame, 15);
}

void Dcar_SendArc(float radius, float angle, float speed) {
    int16_t radius_raw = (int16_t)(radius * SCALE_ANGLE);
    int16_t angle_raw = (int16_t)(angle * SCALE_ANGLE);
    int16_t speed_raw = (int16_t)(speed * SCALE_VELOCITY);

    /* Frame: Header(5) + Len(1) + Data(6) + Tail(1) + Checksum(2) = 15 bytes */
    uint8_t frame[15];
    frame[0] = FRAME_HEADER;
    frame[1] = ROBOT_ID;
    frame[2] = PC_ID;
    frame[3] = CMD_MOTION_BASE;
    frame[4] = SUB_CMD_ARC_DISP;
    frame[5] = 0x06;
    
    memcpy(&frame[6], &radius_raw, 2);
    memcpy(&frame[8], &angle_raw, 2);
    memcpy(&frame[10], &speed_raw, 2);
    
    frame[12] = FRAME_TAIL;
    _add_checksum(frame, 0x06);
    _send_frame(frame, 15);
}

void Dcar_RequestOdomSingle(uint8_t freq) {
    /* Frame: Header(5) + Len(1) + Data(2) + Tail(1) + Checksum(2) = 11 bytes */
    uint8_t frame[11];
    frame[0] = FRAME_HEADER;
    frame[1] = ROBOT_ID;
    frame[2] = PC_ID;
    frame[3] = CMD_DATA_ACCESS;
    frame[4] = SUB_CMD_ODOM_DATA1;
    frame[5] = 0x02;
    frame[6] = ODOM_ACCESS_SINGLE;
    frame[7] = freq;
    frame[8] = FRAME_TAIL;
    _add_checksum(frame, 0x02);
    _send_frame(frame, 11);
}

void Dcar_RequestOdomContinuous(uint8_t freq) {
    /* Frame: Header(5) + Len(1) + Data(2) + Tail(1) + Checksum(2) = 11 bytes */
    uint8_t frame[11];
    frame[0] = FRAME_HEADER;
    frame[1] = ROBOT_ID;
    frame[2] = PC_ID;
    frame[3] = CMD_DATA_ACCESS;
    frame[4] = SUB_CMD_ODOM_DATA1;
    frame[5] = 0x02;
    frame[6] = ODOM_ACCESS_CONTINUOUS;
    frame[7] = freq;
    frame[8] = FRAME_TAIL;
    _add_checksum(frame, 0x02);
    _send_frame(frame, 11);
}
