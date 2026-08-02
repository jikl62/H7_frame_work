//
// Created by lenovo on 2026/7/20.
//

#ifndef H7_FRAMEWORK_ROBOT_CONFIG_H
#define H7_FRAMEWORK_ROBOT_CONFIG_H

#include "LK_Motor.h"

/**
 * @brief 飞行机器人单个MF9025V2电机的运行数据
 *
 * feedback由FDCAN接收回调更新；tx_fail_count用于记录发送失败次数。
 */
typedef struct
{
    LK_MOTOR_DATA_Typedef feedback;
    volatile uint32_t tx_fail_count;
} MF9025_Control_t;

extern MF9025_Control_t mf9025;

#endif //H7_FRAMEWORK_ROBOT_CONFIG_H
