#ifndef H7_FRAMEWORK_SYSTEM_INIT_H
#define H7_FRAMEWORK_SYSTEM_INIT_H

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief Fly Robot 系统初始化入口
     *
     * 该函数由 Core/Src/main.c 在启动 FreeRTOS 调度器之前调用。
     * 当前第一阶段仅保留空实现，用于验证 App 骨架能够正常链接。
     */
    void System_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* H7_FRAMEWORK_SYSTEM_INIT_H */