//
// Created by CaoKangqi on 2026/3/15.
//
#include "LK_Motor.h"
#include "BSP_FDCAN.h"

/**
 * @brief LK 电机协议解析
 */
void LK_Motor_Resolve(void *instance, uint8_t *RxMessage)
{
    LK_MOTOR_DATA_Typedef *DATA = instance;

    if ((DATA == NULL) || (RxMessage == NULL))
    {
        return;
    }

    const uint8_t command = RxMessage[0];

    /*
     * 0x88/0x81 等回复是命令回显，不包含温度、电流、速度和编码器。
     * 只有状态2和各闭环控制回复具有下面的统一状态字段。
     */
    if (!((command == 0x9CU) ||
          ((command >= 0xA1U) && (command <= 0xA8U))))
    {
        return;
    }

    DATA->offline.last_feed_tick = HAL_GetTick();
    DATA->offline.is_online = true;
    DATA->last_command = command;
    DATA->temp = RxMessage[1];
    DATA->Current = (int16_t)(
        ((uint16_t)RxMessage[3] << 8U) |
        (uint16_t)RxMessage[2]
    );
    DATA->lastRawSpeed = DATA->rawSpeed;
    DATA->rawSpeed = (int16_t)(
        ((uint16_t)RxMessage[5] << 8U) |
        (uint16_t)RxMessage[4]
    );
    DATA->lastRawEncode = DATA->rawEncode;
    DATA->rawEncode     = ((uint16_t)RxMessage[7] << 8 | RxMessage[6]);
    if(DATA->State != 0U)
    {
        int32_t diff = DATA->rawEncode - DATA->lastRawEncode;
        if(diff < -40000)
            DATA->round++;
        else if(diff > 40000)
            DATA->round--;
        DATA->lastConEncode = DATA->conEncode;
        DATA->conEncode =
            (float)DATA->round * 360.0f +
            (float)DATA->rawEncode * 360.0f / 65536.0f;
    }
    else
    {
        DATA->lastRawEncode = DATA->rawEncode;
        DATA->round = 0;
        DATA->conEncode =
            (float)DATA->rawEncode * 360.0f / 65536.0f;
        DATA->lastConEncode = DATA->conEncode;
        DATA->State = 1U;
    }

    DATA->rx_count++;
}

static uint8_t LK_Motor_Simple_Command(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id,
    uint8_t command)
{
    uint8_t data[8] = {
        command, 0U, 0U, 0U, 0U, 0U, 0U, 0U
    };

    return FDCAN_Send_Msg(
        hcan,
        0x140U + (uint32_t)motor_id,
        data,
        8U);
}

/**
 * @brief LK iq控制
 */
uint8_t LK_Motor_Iq_Send(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, int16_t iq)
{
    uint8_t data[8];
    const uint16_t raw_iq = (uint16_t)iq;

    data[0] = 0xA1;
    data[1] = 0x00;
    data[2] = 0x00;
    data[3] = 0x00;

    /* 按小端顺序发送，负电流保留int16_t补码。 */
    data[4] = (uint8_t)(raw_iq & 0xFFU);
    data[5] = (uint8_t)((raw_iq >> 8U) & 0xFFU);

    data[6] = 0x00;
    data[7] = 0x00;

    return FDCAN_Send_Msg(hcan, 0x140 + motor_id, data, 8);
}

/**
 * @brief LK 读取电机数据
 */
void LK_Motor_Data_Read(FDCAN_HandleTypeDef* hcan, uint16_t motor_id)
{
    uint8_t data[8];

    data[0] = 0x9C;
    data[1] = 0x00;
    data[2] = 0x00;
    data[3] = 0x00;
    data[4] = 0x00;
    data[5] = 0x00;
    data[6] = 0x00;
    data[7] = 0x00;

    FDCAN_Send_Msg(hcan, 0x140 + motor_id, data, 8);
}

/**
 * @brief 从0x81停止状态恢复瓴控电机运行
 */
uint8_t LK_Motor_Run(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id)
{
    return LK_Motor_Simple_Command(hcan, motor_id, 0x88U);
}

uint8_t LK_Motor_Stop(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id)
{
    return LK_Motor_Simple_Command(hcan, motor_id, 0x81U);
}

uint8_t LK_Motor_Off(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id)
{
    return LK_Motor_Simple_Command(hcan, motor_id, 0x80U);
}

/**
 * @brief 瓴控电机0xA2速度闭环控制
 */
uint8_t LK_Motor_Speed_Send(
    FDCAN_HandleTypeDef *hcan,
    uint16_t motor_id,
    int32_t speed_control)
{
    /* 转为无符号数后拆分字节，负速度同样保留正确的补码。 */
    const uint32_t raw_speed =
        (uint32_t)speed_control;

    uint8_t data[8] = {
        0xA2U,
        0x00U,
        0x00U,
        0x00U,
        (uint8_t)(raw_speed & 0xFFU),
        (uint8_t)((raw_speed >> 8U) & 0xFFU),
        (uint8_t)((raw_speed >> 16U) & 0xFFU),
        (uint8_t)((raw_speed >> 24U) & 0xFFU)
    };

    return FDCAN_Send_Msg(
        hcan,
        0x140U + (uint32_t)motor_id,
        data,
        8U
    );
}
