//
// Created by lenovo on 2026/7/20.
//

#include "Robot_Config.h"
#include "BSP_FDCAN.h"
#include "BSP_UART.h"
#include "Gimbal_Config.h"
#include "Offline_Detector.h"
#include "usart.h"

_Static_assert(GIMBAL_YAW_MOTOR_ID >= 1U &&
               GIMBAL_YAW_MOTOR_ID <= 32U,
               "Yaw motor ID must be in 1..32");
_Static_assert(GIMBAL_PITCH_MOTOR_ID >= 1U &&
               GIMBAL_PITCH_MOTOR_ID <= 32U,
               "Pitch motor ID must be in 1..32");
_Static_assert(GIMBAL_YAW_MOTOR_ID != GIMBAL_PITCH_MOTOR_ID,
               "Pitch and yaw motor IDs must differ");
_Static_assert(GIMBAL_REMOTE_YAW_CHANNEL < SBUS_CHANNEL_COUNT &&
               GIMBAL_REMOTE_PITCH_CHANNEL < SBUS_CHANNEL_COUNT &&
               GIMBAL_REMOTE_ARM_CHANNEL < SBUS_CHANNEL_COUNT,
               "Remote channel index is out of range");

MF9025_Control_t gimbal_pitch_motor = {
    .hfdcan = &hfdcan1,
    .motor_id = GIMBAL_PITCH_MOTOR_ID
};

MF9025_Control_t gimbal_yaw_motor = {
    .hfdcan = &hfdcan1,
    .motor_id = GIMBAL_YAW_MOTOR_ID
};

SBUS_DATA_typedef gimbal_remote = {0};

/* DMA1 可以访问 RAM_D2；64 字节环形缓冲由 BSP_UART 按新增数据分段投递。 */
static uint8_t g_sbus_dma_rx_buffer[64]
    __attribute__((section(".RAM_D2"), aligned(4)));

UART_RX_NODE(
    &huart5,
    100000U,
    0U,
    g_sbus_dma_rx_buffer,
    NULL,
    sizeof(g_sbus_dma_rx_buffer),
    &gimbal_remote,
    SBUS_Resolved
);

/**
 * 瓴控 V2.35：请求和反馈均使用 0x140 + ID。
 * Pitch 在上层，ID=2 -> 0x142；Yaw 在下层，ID=1 -> 0x141。
 */
CAN_RX_NODE(
    FDCAN1,
    0x142U,
    &gimbal_pitch_motor.feedback,
    LK_Motor_Resolve
);

CAN_RX_NODE(
    FDCAN1,
    0x141U,
    &gimbal_yaw_motor.feedback,
    LK_Motor_Resolve
);

OFFLINE_NODE(
    &gimbal_pitch_motor.feedback.offline,
    GIMBAL_MOTOR_FEEDBACK_TIMEOUT_MS,
    GIMBAL
);

OFFLINE_NODE(
    &gimbal_yaw_motor.feedback.offline,
    GIMBAL_MOTOR_FEEDBACK_TIMEOUT_MS,
    GIMBAL
);

OFFLINE_NODE(
    &gimbal_remote.offline,
    GIMBAL_REMOTE_TIMEOUT_MS,
    GROUP_NONE
);
