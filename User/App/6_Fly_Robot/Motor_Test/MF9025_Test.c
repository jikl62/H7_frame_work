#include "MF9025_Test.h"
#include "BSP_FDCAN.h"

/**
 * @brief MF9025最简测试状态
 */
MF9025_Test_State_t g_mf9025_test_state =
{
    .stage                = 0U,
    .run_enqueue_result   = 0xFFU,
    .speed_enqueue_result = 0xFFU
};

/**
 * @brief 发送一次0x88运行命令
 */
uint8_t MF9025_Test_SendRun(
    FDCAN_HandleTypeDef *hfdcan,
    uint16_t motor_id)
{
    /*
     * 瓴控单电机标准帧ID：
     * 0x140 + motor_id
     */
    const uint32_t can_id =
        0x140U + (uint32_t)motor_id;

    uint8_t data[8] =
    {
        0x88U,
        0x00U,
        0x00U,
        0x00U,
        0x00U,
        0x00U,
        0x00U,
        0x00U
    };

    const uint8_t result =
        FDCAN_Send_Msg(
            hfdcan,
            can_id,
            data,
            8U
        );

    g_mf9025_test_state.run_enqueue_result =
        result;

    g_mf9025_test_state.stage = 1U;

    return result;
}

/**
 * @brief 发送一次0xA2速度闭环命令
 */
uint8_t MF9025_Test_SendSpeed(
    FDCAN_HandleTypeDef *hfdcan,
    uint16_t motor_id,
    int32_t speed_control)
{
    const uint32_t can_id =
        0x140U + (uint32_t)motor_id;

    /*
     * 转为uint32_t后按小端顺序拆分。
     * 正负速度都能保留正确的二进制补码。
     */
    const uint32_t raw_speed =
        (uint32_t)speed_control;

    uint8_t data[8] =
    {
        0xA2U,
        0x00U,
        0x00U,
        0x00U,

        (uint8_t)(raw_speed & 0xFFU),
        (uint8_t)((raw_speed >> 8U) & 0xFFU),
        (uint8_t)((raw_speed >> 16U) & 0xFFU),
        (uint8_t)((raw_speed >> 24U) & 0xFFU)
    };

    const uint8_t result =
        FDCAN_Send_Msg(
            hfdcan,
            can_id,
            data,
            8U
        );

    g_mf9025_test_state.speed_enqueue_result =
        result;

    g_mf9025_test_state.stage = 2U;

    return result;
}