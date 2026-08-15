//
// Created by lenovo on 2026/7/20.
//

#ifndef H7_FRAMEWORK_ROBOT_CONFIG_H
#define H7_FRAMEWORK_ROBOT_CONFIG_H

#include "LK_Motor.h"
#include "SBUS.h"

/**
 * @brief 单个 MF9025V2 的通信对象
 */
typedef struct
{
    LK_MOTOR_DATA_Typedef feedback;
    FDCAN_HandleTypeDef *hfdcan;
    uint16_t motor_id;
    volatile uint32_t tx_fail_count;
} MF9025_Control_t;

extern MF9025_Control_t gimbal_pitch_motor;
extern MF9025_Control_t gimbal_yaw_motor;
extern SBUS_DATA_typedef gimbal_remote;

#endif //H7_FRAMEWORK_ROBOT_CONFIG_H
