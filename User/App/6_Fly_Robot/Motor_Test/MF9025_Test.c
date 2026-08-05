#include "MF9025_Test.h"
#include "Horizon_MATH.h"

uint8_t MF9025_Test_PID_Init(
    MF9025_Control_t *control,
    FDCAN_HandleTypeDef *hfdcan,
    uint16_t motor_id,
    float target_speed_deg_s)
{
    if ((control == NULL) || (hfdcan == NULL))
    {
        return 1U;
    }

    /*
     * 外环输入/反馈均为度每秒，输出为瓴控电流原始值。
     * 先给足启动电流，同时用积分限幅避免持续饱和。
     */
    float speed_pid_param[3] = {1.20f, 0.015f, 0.0f};
    PID_Init(
        &control->speed_pid,
        1000.0f,
        350.0f,
        speed_pid_param,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0U,
        Integral_Limit | Trapezoid_Intergral
    );

    /*
     * 内环输出是叠加在电流给定上的修正量，最终A1命令限幅到±1200。
     */
    float current_pid_param[3] = {0.25f, 0.002f, 0.0f};
    PID_Init(
        &control->current_pid,
        300.0f,
        150.0f,
        current_pid_param,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0U,
        Integral_Limit | Trapezoid_Intergral
    );

    (void)PID_Clear(&control->speed_pid);
    (void)PID_Clear(&control->current_pid);

    control->hfdcan = hfdcan;
    control->motor_id = motor_id;
    control->target_speed_deg_s = target_speed_deg_s;
    control->current_reference = 0.0f;
    control->iq_command = 0;
    control->speed_loop_divider = 0U;
    control->initialized = 1U;

    const uint8_t result = LK_Motor_Run(hfdcan, motor_id);
    if (result != 0U)
    {
        control->tx_fail_count++;
    }

    return result;
}

void MF9025_Test_PID_Update(MF9025_Control_t *control)
{
    if ((control == NULL) ||
        (control->initialized == 0U) ||
        (control->hfdcan == NULL))
    {
        return;
    }

    /* 外速度环100Hz：速度误差转换为目标电流。 */
    if (control->speed_loop_divider == 0U)
    {
        control->current_reference = PID_Calculate(
            &control->speed_pid,
            (float)control->feedback.rawSpeed,
            control->target_speed_deg_s
        );
    }

    control->speed_loop_divider++;
    if (control->speed_loop_divider >= 10U)
    {
        control->speed_loop_divider = 0U;
    }

    /* 内电流环：用实测电流修正目标电流，再交给A1电流控制命令。 */
    const float current_correction = PID_Calculate(
        &control->current_pid,
        (float)control->feedback.Current,
        control->current_reference
    );

    const float iq_command = MATH_Limit_float(
        1200.0f,
        -1200.0f,
        control->current_reference + current_correction
    );

    control->iq_command = (int16_t)iq_command;

    if (LK_Motor_Iq_Send(
            control->hfdcan,
            control->motor_id,
            control->iq_command) != 0U)
    {
        control->tx_fail_count++;
    }
}
