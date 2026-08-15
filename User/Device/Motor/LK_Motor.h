//
// Created by CaoKangqi on 2026/3/15.
//

#ifndef H7_FRAMEWORK_LK_MOTOR_H
#define H7_FRAMEWORK_LK_MOTOR_H

#include "fdcan.h"
#include "Offline_Detector.h"


typedef struct
{
    Offline_Check_t offline;
    uint8_t  temp;          // 电机温度
    int16_t  Current;       // 转矩电流反馈，带正负方向

    int16_t  rawSpeed;
    int16_t  lastRawSpeed;

    uint16_t rawEncode;
    uint16_t lastRawEncode;

    int32_t round;

    float conEncode;
    float lastConEncode;

    uint8_t State;
    uint8_t last_command;
    volatile uint32_t rx_count;

}LK_MOTOR_DATA_Typedef;

void LK_Motor_Resolve(void *instance, uint8_t *RxMessage);
uint8_t LK_Motor_Iq_Send(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, int16_t iq);
void LK_Motor_Data_Read(FDCAN_HandleTypeDef* hcan, uint16_t motor_id);

/**
 * @brief 从0x81停止状态恢复瓴控电机运行
 * @return 0表示发送入队成功，1表示发送入队失败
 */
uint8_t LK_Motor_Run(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id
);

uint8_t LK_Motor_Stop(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id
);

uint8_t LK_Motor_Off(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id
);

/**
 * @brief 瓴控电机0xA2速度闭环控制
 * @param speed_control 速度控制量，单位0.01度/秒
 * @return 0表示发送入队成功，1表示发送入队失败
 */
uint8_t LK_Motor_Speed_Send(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id,
    int32_t speed_control
);

#endif //G4_FRAMEWORK_LK_MOTOR_H
