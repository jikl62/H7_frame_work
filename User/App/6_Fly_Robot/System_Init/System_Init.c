#include "System_Init.h"

#include "BSP_DWT.h"
#include "BSP_FDCAN.h"
#include "BSP_UART.h"
#include "fdcan.h"
#include "IMU_Task.h"
#include "Robot_Cmd.h"
#include "main.h"


void System_Init(void)
{
    /*
     * 初始化DWT时间基准。
     *
     * 当前STM32H723系统主频为550MHz。
     */
    DWT_Init(550U);

    /*
     * DM-MC-Board02 的接收机/PWM 5V 由 PC15 高电平使能。
     * Cube 生成代码默认拉低，若不在此开启，RF206S 不会工作。
     */
    HAL_GPIO_WritePin(
        POWER_5V_GPIO_Port,
        POWER_5V_Pin,
        GPIO_PIN_SET);
    DWT_Delay_ms(10.0f);

    /*
     * 启动FDCAN1并使用FIFO0接收标准CAN帧。
     * CubeMX底层初始化已由main()中的MX_FDCAN1_Init()完成。
     */
    FDCAN_Config(
        &hfdcan1,
        FDCAN_RX_FIFO0
    );

    /*
     * 扫描CAN_Reg_Sec，将Robot_Config.c中的0x142节点
     * 注册到BSP_FDCAN接收分发表。
     */
    BSP_CAN_Auto_Init();

    /* 启动 UART5 环形 DMA，并注册 W.BUS(S.BUS) 流解析器。 */
    Auto_UART_Router_Init();

    Robot_Cmd_Init();

    /*
     * 初始化IMU模块和BMI088。
     */
    (void)IMU_Init();
}
