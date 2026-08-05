#ifndef H7_FRAMEWORK_MF9025_TEST_H
#define H7_FRAMEWORK_MF9025_TEST_H

#include <stdint.h>
#include "Robot_Config.h"

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief 初始化单个MF9025的速度-电流双环PID并发送运行命令
     * @param control            电机控制结构体
     * @param hfdcan             使用的FDCAN
     * @param motor_id           电机ID
     * @param target_speed_deg_s 目标速度，单位度/秒
     * @return 0：运行命令成功加入发送FIFO；1：失败
     */
    uint8_t MF9025_Test_PID_Init(
        MF9025_Control_t *control,
        FDCAN_HandleTypeDef *hfdcan,
        uint16_t motor_id,
        float target_speed_deg_s
    );

    /**
     * @brief 执行一次速度外环和电流内环计算，并发送A1电流命令
     * @note 由Motor_Task每1ms调用；电流内环1kHz，速度外环内部10分频为100Hz。
     */
    void MF9025_Test_PID_Update(MF9025_Control_t *control);

#ifdef __cplusplus
}
#endif

#endif /* H7_FRAMEWORK_MF9025_TEST_H */
