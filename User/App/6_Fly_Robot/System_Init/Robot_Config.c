//
// Created by lenovo on 2026/7/20.
//

#include "Robot_Config.h"
#include "BSP_FDCAN.h"

/**
 * @brief ID为2的MF9025V2电机对象
 */
MF9025_Control_t mf9025 = {0};

/**
 * @brief 注册MF9025V2的CAN反馈节点
 *
 * 当前使用瓴控CAN协议V2.35：命令与回复均使用0x140 + motor_id。
 * motor_id为2，因此FDCAN1接收ID为0x142。
 */
CAN_RX_NODE(
    FDCAN1,
    0x142U,
    &mf9025.feedback,
    LK_Motor_Resolve
);
