#ifndef H7_FRAMEWORK_SYSTEM_INIT_H
#define H7_FRAMEWORK_SYSTEM_INIT_H

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief Fly Robot 系统初始化入口
     *
     * 该函数由 Core/Src/main.c 在启动 FreeRTOS 调度器之前调用。
     * 完成电源、FDCAN、UART/S.BUS、命令模块和 BMI088 初始化。
     */
    void System_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* H7_FRAMEWORK_SYSTEM_INIT_H */
