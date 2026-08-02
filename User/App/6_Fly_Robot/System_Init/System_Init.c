#include "System_Init.h"

#include "BSP_DWT.h"
#include "BSP_FDCAN.h"
#include "fdcan.h"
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
     * 启动FDCAN1并使用FIFO0接收标准CAN帧。
     * CubeMX底层初始化已由main()中的MX_FDCAN1_Init()完成。
     */
    FDCAN_Config(
        &hfdcan1,
        FDCAN_RX_FIFO0
    );
    FDCAN_Config(
        &hfdcan2,
        FDCAN_RX_FIFO1);

    /*
     * 扫描CAN_Reg_Sec，将Robot_Config.c中的0x142节点
     * 注册到BSP_FDCAN接收分发表。
     */
    BSP_CAN_Auto_Init();

    /*
     * 初始化IMU模块和BMI088。
     */
    (void)IMU_Init();
}
