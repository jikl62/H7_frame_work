#include "All_Task.h"

#include "Gimbal_Task.h"
#include "IMU_Task.h"
#include "Offline_Detector.h"
#include "Robot_Config.h"
#include "Vofa.h"
#include "cmsis_os2.h"
#include "usart.h"

void IMU_Task(void *argument)
{
    (void)argument;
    uint32_t next_wakeup_tick = osKernelGetTickCount();

    for (;;)
    {
        IMU_Update();
        next_wakeup_tick += 1U;
        (void)osDelayUntil(next_wakeup_tick);
    }
}

void Motor_Task(void *argument)
{
    (void)argument;
    Gimbal_Init();

    /* 等待接收机、IMU 和电机驱动上电；期间控制状态保持 DISARMED。 */
    (void)osDelay(500U);
    uint32_t next_wakeup_tick = osKernelGetTickCount();

    for (;;)
    {
        Gimbal_Update();
        next_wakeup_tick += 1U;
        (void)osDelayUntil(next_wakeup_tick);
    }
}

/**
 * @brief VOFA JustFloat 100 Hz 调试输出（USART1，115200）。
 *
 * ch0..3: pitch/yaw 实际角与目标角(deg)
 * ch4..7: pitch/yaw 实际角速度与目标角速度(deg/s)
 * ch8..9: pitch/yaw A1 电流命令原始值
 * ch10:   云台状态；ch11: 故障位掩码
 */
void StartTask01(void *argument)
{
    (void)argument;
    uint32_t next_wakeup_tick = osKernelGetTickCount();

    for (;;)
    {
        IMU_Data_t imu;
        Gimbal_Status_t gimbal;
        (void)IMU_GetSnapshot(&imu);
        (void)Gimbal_GetStatusSnapshot(&gimbal);

        VOFA_JustFloat(
            &huart1,
            12U,
            imu.attitude.pitch_deg,
            gimbal.pitch_target_deg,
            imu.attitude.yaw_total_deg,
            gimbal.yaw_target_deg,
            imu.attitude.pitch_rate_deg_s,
            gimbal.pitch_target_rate_deg_s,
            imu.attitude.yaw_rate_deg_s,
            gimbal.yaw_target_rate_deg_s,
            (float)gimbal.pitch_iq_command,
            (float)gimbal.yaw_iq_command,
            (float)gimbal.state,
            (float)gimbal.fault_flags);

        next_wakeup_tick += 10U;
        (void)osDelayUntil(next_wakeup_tick);
    }
}

/**
 * @brief 50 Hz 离线监测，不占用 1 kHz 控制任务的执行时间。
 */
void StartTask02(void *argument)
{
    (void)argument;
    uint32_t next_wakeup_tick = osKernelGetTickCount();

    for (;;)
    {
        Offline_Monitor();
        next_wakeup_tick += 20U;
        (void)osDelayUntil(next_wakeup_tick);
    }
}

void MY_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    (void)htim;
}
