#include "System_Init.h"

#include "BSP_DWT.h"
#include "IMU_Task.h"


void System_Init(void)
{
    /*
     * 初始化DWT时间基准。
     *
     * 当前STM32H723系统主频为550MHz。
     */
    DWT_Init(550U);

    /*
     * 初始化IMU模块和BMI088。
     */
    (void)IMU_Init();
}