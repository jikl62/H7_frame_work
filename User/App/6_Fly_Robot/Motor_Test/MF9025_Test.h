#ifndef H7_FRAMEWORK_MF9025_TEST_H
#define H7_FRAMEWORK_MF9025_TEST_H

#include <stdint.h>
#include "fdcan.h"

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief MF9025最简发送测试状态
     *
     * stage：
     * 0：尚未发送
     * 1：已经执行运行命令发送
     * 2：已经执行速度命令发送
     *
     * enqueue_result：
     * 0：成功加入FDCAN发送FIFO
     * 1：加入发送FIFO失败
     * 0xFF：尚未执行
     */
    typedef struct
    {
        volatile uint8_t stage;

        volatile uint8_t run_enqueue_result;
        volatile uint8_t speed_enqueue_result;

    } MF9025_Test_State_t;

    /**
     * @brief 测试状态的唯一全局实例
     *
     * 仅用于Ozone观察，不放在All_Task.c中。
     */
    extern MF9025_Test_State_t g_mf9025_test_state;

    /**
     * @brief 发送一次0x88运行命令
     *
     * @param hfdcan   使用的FDCAN
     * @param motor_id 电机ID
     *
     * @return 0：成功加入发送FIFO；1：失败
     */
    uint8_t MF9025_Test_SendRun(
        FDCAN_HandleTypeDef *hfdcan,
        uint16_t motor_id
    );

    /**
     * @brief 发送一次0xA2速度闭环命令
     *
     * @param hfdcan       使用的FDCAN
     * @param motor_id     电机ID
     * @param speed_control 速度控制值，单位0.01度/秒
     *
     * @return 0：成功加入发送FIFO；1：失败
     */
    uint8_t MF9025_Test_SendSpeed(
        FDCAN_HandleTypeDef *hfdcan,
        uint16_t motor_id,
        int32_t speed_control
    );

#ifdef __cplusplus
}
#endif

#endif /* H7_FRAMEWORK_MF9025_TEST_H */