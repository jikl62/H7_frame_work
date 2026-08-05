//
// Created by lenovo on 2026/7/20.
//

#ifndef H7_FRAMEWORK_ROBOT_CONFIG_H
#define H7_FRAMEWORK_ROBOT_CONFIG_H

#include "LK_Motor.h"
#include "Classic_Control.h"

/**
 * @brief 飞行机器人单个MF9025V2电机的运行数据
 *
 * feedback由FDCAN接收回调更新；tx_fail_count用于记录发送失败次数。
 */
typedef struct
{
    LK_MOTOR_DATA_Typedef feedback;

    /* 外环：速度误差 -> 目标电流。 */
    PID_t speed_pid;

    /* 内环：电流误差 -> A1 电流命令修正量。 */
    PID_t current_pid;

    FDCAN_HandleTypeDef *hfdcan;
    uint16_t motor_id;

    float target_speed_deg_s;
    float current_reference;
    int16_t iq_command;

    volatile uint32_t tx_fail_count;
    uint8_t speed_loop_divider;
    uint8_t initialized;
} MF9025_Control_t;

extern MF9025_Control_t mf9025;

#endif //H7_FRAMEWORK_ROBOT_CONFIG_H
