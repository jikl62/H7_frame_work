#ifndef H7_FRAMEWORK_ALL_TASK_H
#define H7_FRAMEWORK_ALL_TASK_H

#include "tim.h"

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief App 层定时器周期回调
     *
     * Core/Src/main.c 中的 HAL_TIM_PeriodElapsedCallback()
     * 会调用这个函数。
     *
     * @param htim 发生周期中断的定时器句柄
     */
    void MY_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* H7_FRAMEWORK_ALL_TASK_H */