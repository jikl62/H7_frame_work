#include "All_Task.h"
#include "cmsis_os2.h"
#include "IMU_Task.h"
#include "Vofa.h"
#include  "usart.h"
#include "Robot_Config.h"
#include "fdcan.h"


/**
 * @brief IMU任务
 *
 * 当前阶段暂时使用RTOS Tick轮询。
 * 等BMI088数据链路、坐标系和校准功能验证完成后，
 * 再改为DRDY中断通知。
 */
void IMU_Task(void *argument)
{
  (void)argument;

    /*
    * 当前FreeRTOS Tick周期为1 ms，
    * 因此每次增加1 Tick，对应IMU任务目标频率1000 Hz。
    *
    * 这是函数内部常量，不会产生额外全局符号。
    */
    const uint32_t period_ticks =1U;


    /*
     * 保存绝对唤醒时刻。
     *
     * 后续每轮都在这个基准上累加，而不是从当前时刻重新延时，
     * 从而避免任务执行时间逐轮累积到周期中。
     */
    uint32_t next_wakeup_tick =osKernelGetTickCount();

    for (;;)
    {
        /*
         * 执行一次IMU模块更新：
         * - 计算真实dt
         * - 读取BMI088
         * - 更新模块状态
         */
        IMU_Update();
        /*
         * 计算下一次绝对唤醒时刻。
         */
        next_wakeup_tick+=period_ticks;

        /*
         * 阻塞到指定的绝对系统Tick。
         */
        (void)osDelayUntil(next_wakeup_tick);
    }
}


/**
 * @brief ID为2的MF9025V2单电机测试任务
 *
 * 使用FDCAN1和瓴控CAN协议V2.35，以100Hz发送30rpm速度闭环命令。
 */
void Motor_Task(void *argument)
{
    (void)argument;

    const uint16_t motor_id = 2U;
    const int32_t speed_command = 18000;
    const uint32_t period_ticks = 10U;

    /* 等待系统、电机驱动器和CAN收发器稳定。 */
    (void)osDelay(300U);

    /* 恢复运行；发送FIFO临时繁忙时仅重试一次。 */
    if (LK_Motor_Run(
            &hfdcan1,
            motor_id) != 0U)
    {
        (void)osDelay(5U);

        if (LK_Motor_Run(
                &hfdcan1,
                motor_id) != 0U)
        {
            mf9025.tx_fail_count++;
        }
    }

    /* 给电机驱动器预留运行状态切换时间。 */
    (void)osDelay(20U);

    uint32_t next_wakeup_tick =
        osKernelGetTickCount();

    for (;;)
    {
        /* 18000 × 0.01度/秒 = 180度/秒 = 30rpm。 */
        if (LK_Motor_Speed_Send(
                &hfdcan1,
                motor_id,
                speed_command) != 0U)
        {
            mf9025.tx_fail_count++;
        }

        next_wakeup_tick += period_ticks;

        (void)osDelayUntil(
            next_wakeup_tick
        );
    }
}


/**
 * @brief 通过USART1向VOFA+发送IMU调试波形
 *
 * 输出频率：100Hz
 *
 * I0：陀螺仪X轴角速度，rad/s
 * I1：陀螺仪Y轴角速度，rad/s
 * I2：陀螺仪Z轴角速度，rad/s
 * I3：Pitch角，deg
 * I4：Yaw角，deg
 * I5：连续Yaw角，deg
 */
void StartTask01(void *argument)
{
    (void)argument;

    /**
     * FreeRTOS Tick为1ms。
     * 10 Tick发送一次，即100Hz。
     */
    const uint32_t output_period_ticks = 10U;

    uint32_t next_wakeup_tick =
        osKernelGetTickCount();

    for (;;)
    {
        next_wakeup_tick += output_period_ticks;

        (void)osDelayUntil(next_wakeup_tick);

        /**
         * 获取IMU模块的只读数据。
         */
        const IMU_Data_t *imu =
            IMU_GetData();

        if (imu == NULL)
        {
            continue;
        }

        /**
         * 只有零漂校准和姿态解算完成后才发送。
         */
        if (imu->status.state != IMU_STATE_RUNNING)
        {
            continue;
        }

        /**
         * USART1发送JustFloat数据。
         */

        /*
        VOFA_JustFloat(
            &huart1,






            6U,

            imu->measurement.gyro_corrected_rad_s[0],
            imu->measurement.gyro_corrected_rad_s[1],
            imu->measurement.gyro_corrected_rad_s[2],

            imu->attitude.pitch_deg,
            imu->attitude.yaw_deg,
            imu->attitude.yaw_total_deg
        );

        */
        VOFA_JustFloat(
    &huart1,
    6U,
    1.0f,
    2.0f,
    3.0f,
    4.0f,
    5.0f,
    6.0f
);



    }
}









/**
 * @brief App层定时器周期回调
 */
void MY_TIM_PeriodElapsedCallback(
    TIM_HandleTypeDef *htim)
{
    (void)htim;
}
