#include "Gimbal_Task.h"

#include <math.h>
#include <string.h>

#include "Classic_Control.h"
#include "Gimbal_Config.h"
#include "Horizon_MATH.h"
#include "IMU_Task.h"
#include "LK_Motor.h"
#include "Robot_Cmd.h"
#include "Robot_Config.h"

typedef struct
{
    MF9025_Control_t *motor;
    PID_t angle_pid;
    PID_t rate_pid;
    float motor_sign;
    float target_limit_deg;
    float encoder_limit_deg;
    float current_limit;
    float target_angle_deg;
    float center_angle_deg;
    float encoder_zero_deg;
    float target_rate_deg_s;
    int16_t iq_command;
    uint8_t consecutive_tx_failures;
} Gimbal_Axis_t;

static Gimbal_Axis_t s_pitch_axis;
static Gimbal_Axis_t s_yaw_axis;
static Gimbal_Status_t s_status;
static uint32_t s_arming_started_tick;
static uint8_t s_motor_poll_divider;

static float Gimbal_Clamp(float value, float minimum, float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }
    if (value < minimum)
    {
        return minimum;
    }
    return value;
}

static void Gimbal_CopyMotorFeedback(
    const MF9025_Control_t *motor,
    LK_MOTOR_DATA_Typedef *snapshot)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(snapshot, &motor->feedback, sizeof(*snapshot));
    __set_PRIMASK(primask);
}

static uint8_t Gimbal_MotorIsOnline(
    const LK_MOTOR_DATA_Typedef *feedback,
    uint32_t now)
{
    return ((feedback->rx_count > 0U) &&
            ((now - feedback->offline.last_feed_tick) <=
             GIMBAL_MOTOR_FEEDBACK_TIMEOUT_MS)) ? 1U : 0U;
}

static void Gimbal_InitAxis(
    Gimbal_Axis_t *axis,
    MF9025_Control_t *motor,
    float motor_sign,
    float target_limit_deg,
    float encoder_limit_deg,
    float rate_limit_deg_s,
    float current_limit,
    const float angle_gains[3],
    const float rate_gains[3])
{
    memset(axis, 0, sizeof(*axis));
    axis->motor = motor;
    axis->motor_sign = motor_sign;
    axis->target_limit_deg = target_limit_deg;
    axis->encoder_limit_deg = encoder_limit_deg;
    axis->current_limit = current_limit;

    PID_Init(&axis->angle_pid,
             rate_limit_deg_s,
             0.0f,
             (float *)angle_gains,
             0.0f,
             0.0f,
             0.0f,
             0.0f,
             0U,
             NONE);
    PID_Init(&axis->rate_pid,
             current_limit,
             current_limit * 0.45f,
             (float *)rate_gains,
             0.0f,
             0.0f,
             0.0f,
             0.0f,
             0U,
             Integral_Limit | Trapezoid_Intergral);
    (void)PID_Clear(&axis->angle_pid);
    (void)PID_Clear(&axis->rate_pid);
}

void Gimbal_Init(void)
{
    const float pitch_angle_gains[3] = {
        GIMBAL_PITCH_ANGLE_KP,
        GIMBAL_PITCH_ANGLE_KI,
        GIMBAL_PITCH_ANGLE_KD
    };
    const float pitch_rate_gains[3] = {
        GIMBAL_PITCH_RATE_KP,
        GIMBAL_PITCH_RATE_KI,
        GIMBAL_PITCH_RATE_KD
    };
    const float yaw_angle_gains[3] = {
        GIMBAL_YAW_ANGLE_KP,
        GIMBAL_YAW_ANGLE_KI,
        GIMBAL_YAW_ANGLE_KD
    };
    const float yaw_rate_gains[3] = {
        GIMBAL_YAW_RATE_KP,
        GIMBAL_YAW_RATE_KI,
        GIMBAL_YAW_RATE_KD
    };

    Gimbal_InitAxis(&s_pitch_axis,
                    &gimbal_pitch_motor,
                    GIMBAL_PITCH_MOTOR_SIGN,
                    GIMBAL_PITCH_TARGET_LIMIT_DEG,
                    GIMBAL_PITCH_ENCODER_LIMIT_DEG,
                    GIMBAL_PITCH_RATE_LIMIT_DPS,
                    GIMBAL_PITCH_IQ_LIMIT,
                    pitch_angle_gains,
                    pitch_rate_gains);
    Gimbal_InitAxis(&s_yaw_axis,
                    &gimbal_yaw_motor,
                    GIMBAL_YAW_MOTOR_SIGN,
                    GIMBAL_YAW_TARGET_LIMIT_DEG,
                    GIMBAL_YAW_ENCODER_LIMIT_DEG,
                    GIMBAL_YAW_RATE_LIMIT_DPS,
                    GIMBAL_YAW_IQ_LIMIT,
                    yaw_angle_gains,
                    yaw_rate_gains);

    memset(&s_status, 0, sizeof(s_status));
    s_status.state = GIMBAL_STATE_DISARMED;
}

static void Gimbal_SendZeroAndStop(void)
{
    if (LK_Motor_Iq_Send(s_pitch_axis.motor->hfdcan,
                         s_pitch_axis.motor->motor_id,
                         0) != 0U)
    {
        s_pitch_axis.motor->tx_fail_count++;
    }
    if (LK_Motor_Iq_Send(s_yaw_axis.motor->hfdcan,
                         s_yaw_axis.motor->motor_id,
                         0) != 0U)
    {
        s_yaw_axis.motor->tx_fail_count++;
    }
    (void)LK_Motor_Stop(s_pitch_axis.motor->hfdcan,
                        s_pitch_axis.motor->motor_id);
    (void)LK_Motor_Stop(s_yaw_axis.motor->hfdcan,
                        s_yaw_axis.motor->motor_id);
    s_pitch_axis.iq_command = 0;
    s_yaw_axis.iq_command = 0;
}

static void Gimbal_EnterFault(uint32_t flags)
{
    if (s_status.state != GIMBAL_STATE_FAULT)
    {
        Gimbal_SendZeroAndStop();
    }
    s_status.fault_flags |= flags;
    s_status.state = GIMBAL_STATE_FAULT;
}

static uint8_t Gimbal_SendAxisCurrent(
    Gimbal_Axis_t *axis,
    float logical_current)
{
    const float limited = Gimbal_Clamp(
        logical_current,
        -axis->current_limit,
        axis->current_limit);
    axis->iq_command = (int16_t)(axis->motor_sign * limited);

    if (LK_Motor_Iq_Send(axis->motor->hfdcan,
                         axis->motor->motor_id,
                         axis->iq_command) != 0U)
    {
        axis->motor->tx_fail_count++;
        if (axis->consecutive_tx_failures < UINT8_MAX)
        {
            axis->consecutive_tx_failures++;
        }
        return 0U;
    }

    axis->consecutive_tx_failures = 0U;
    return 1U;
}

static void Gimbal_UpdateAxis(
    Gimbal_Axis_t *axis,
    float angle_feedback_deg,
    float rate_feedback_deg_s,
    float command_rate_deg_s,
    float dt_s,
    const LK_MOTOR_DATA_Typedef *motor_feedback)
{
    axis->target_angle_deg += command_rate_deg_s * dt_s;
    axis->target_angle_deg = Gimbal_Clamp(
        axis->target_angle_deg,
        axis->center_angle_deg - axis->target_limit_deg,
        axis->center_angle_deg + axis->target_limit_deg);

    axis->target_rate_deg_s = PID_Calculate(
        &axis->angle_pid,
        angle_feedback_deg,
        axis->target_angle_deg);

    float logical_current = PID_Calculate(
        &axis->rate_pid,
        rate_feedback_deg_s,
        axis->target_rate_deg_s);

    const float encoder_relative = axis->motor_sign *
        (motor_feedback->conEncode - axis->encoder_zero_deg);
    if (((encoder_relative >= axis->encoder_limit_deg) &&
         (logical_current > 0.0f)) ||
        ((encoder_relative <= -axis->encoder_limit_deg) &&
         (logical_current < 0.0f)))
    {
        logical_current = 0.0f;
        (void)PID_Clear(&axis->rate_pid);
    }

    (void)Gimbal_SendAxisCurrent(axis, logical_current);
}

static void Gimbal_PollMotors(void)
{
    if (++s_motor_poll_divider < GIMBAL_MOTOR_POLL_PERIOD_MS)
    {
        return;
    }
    s_motor_poll_divider = 0U;
    LK_Motor_Data_Read(s_pitch_axis.motor->hfdcan,
                       s_pitch_axis.motor->motor_id);
    LK_Motor_Data_Read(s_yaw_axis.motor->hfdcan,
                       s_yaw_axis.motor->motor_id);
}

void Gimbal_Update(void)
{
    IMU_Data_t imu;
    Gimbal_Command_t command;
    LK_MOTOR_DATA_Typedef pitch_feedback;
    LK_MOTOR_DATA_Typedef yaw_feedback;
    const uint32_t now = HAL_GetTick();

    (void)IMU_GetSnapshot(&imu);
    (void)Robot_Cmd_GetSnapshot(&command);
    Gimbal_CopyMotorFeedback(s_pitch_axis.motor, &pitch_feedback);
    Gimbal_CopyMotorFeedback(s_yaw_axis.motor, &yaw_feedback);

    const uint8_t remote_ready =
        (uint8_t)((command.valid != 0U) &&
                  ((now - command.update_tick) <=
                   GIMBAL_REMOTE_TIMEOUT_MS));
    const uint8_t imu_ready =
        (uint8_t)((imu.status.state == IMU_STATE_RUNNING) &&
                  (imu.status.data_valid != 0U));
    const uint8_t pitch_ready =
        Gimbal_MotorIsOnline(&pitch_feedback, now);
    const uint8_t yaw_ready =
        Gimbal_MotorIsOnline(&yaw_feedback, now);

    s_status.pitch_feedback_deg = imu.attitude.pitch_deg;
    s_status.yaw_feedback_deg = imu.attitude.yaw_total_deg;
    s_status.pitch_encoder_relative_deg = s_pitch_axis.motor_sign *
        (pitch_feedback.conEncode - s_pitch_axis.encoder_zero_deg);
    s_status.yaw_encoder_relative_deg = s_yaw_axis.motor_sign *
        (yaw_feedback.conEncode - s_yaw_axis.encoder_zero_deg);

    if (s_status.state == GIMBAL_STATE_DISARMED)
    {
        Gimbal_PollMotors();
        if ((command.arm_request != 0U) &&
            (remote_ready != 0U) &&
            (imu_ready != 0U) &&
            (pitch_ready != 0U) &&
            (yaw_ready != 0U))
        {
            s_pitch_axis.center_angle_deg = imu.attitude.pitch_deg;
            s_yaw_axis.center_angle_deg = imu.attitude.yaw_total_deg;
            s_pitch_axis.target_angle_deg = s_pitch_axis.center_angle_deg;
            s_yaw_axis.target_angle_deg = s_yaw_axis.center_angle_deg;
            s_pitch_axis.encoder_zero_deg = pitch_feedback.conEncode;
            s_yaw_axis.encoder_zero_deg = yaw_feedback.conEncode;
            (void)PID_Clear(&s_pitch_axis.angle_pid);
            (void)PID_Clear(&s_pitch_axis.rate_pid);
            (void)PID_Clear(&s_yaw_axis.angle_pid);
            (void)PID_Clear(&s_yaw_axis.rate_pid);
            (void)LK_Motor_Run(s_pitch_axis.motor->hfdcan,
                               s_pitch_axis.motor->motor_id);
            (void)LK_Motor_Run(s_yaw_axis.motor->hfdcan,
                               s_yaw_axis.motor->motor_id);
            s_arming_started_tick = now;
            s_status.fault_flags = GIMBAL_FAULT_NONE;
            s_status.state = GIMBAL_STATE_ARMING;
        }
        return;
    }

    if (s_status.state == GIMBAL_STATE_FAULT)
    {
        Gimbal_PollMotors();
        if (command.arm_request == 0U)
        {
            s_status.state = GIMBAL_STATE_DISARMED;
            s_status.fault_flags = GIMBAL_FAULT_NONE;
        }
        return;
    }

    if ((command.arm_request == 0U) || (remote_ready == 0U))
    {
        Gimbal_SendZeroAndStop();
        s_status.state = GIMBAL_STATE_DISARMED;
        s_status.fault_flags =
            (remote_ready == 0U) ? GIMBAL_FAULT_REMOTE : GIMBAL_FAULT_NONE;
        return;
    }

    uint32_t fault = GIMBAL_FAULT_NONE;
    if (imu_ready == 0U) fault |= GIMBAL_FAULT_IMU;
    if (pitch_ready == 0U) fault |= GIMBAL_FAULT_PITCH_MOTOR;
    if (yaw_ready == 0U) fault |= GIMBAL_FAULT_YAW_MOTOR;
    if ((pitch_feedback.temp >= GIMBAL_MOTOR_MAX_TEMPERATURE_C) ||
        (yaw_feedback.temp >= GIMBAL_MOTOR_MAX_TEMPERATURE_C))
    {
        fault |= GIMBAL_FAULT_TEMPERATURE;
    }

    const float pitch_relative = s_pitch_axis.motor_sign *
        (pitch_feedback.conEncode - s_pitch_axis.encoder_zero_deg);
    const float yaw_relative = s_yaw_axis.motor_sign *
        (yaw_feedback.conEncode - s_yaw_axis.encoder_zero_deg);
    if ((fabsf(pitch_relative) >
         (s_pitch_axis.encoder_limit_deg + GIMBAL_LIMIT_FAULT_MARGIN_DEG)) ||
        (fabsf(yaw_relative) >
         (s_yaw_axis.encoder_limit_deg + GIMBAL_LIMIT_FAULT_MARGIN_DEG)))
    {
        fault |= GIMBAL_FAULT_LIMIT;
    }

    if (fault != GIMBAL_FAULT_NONE)
    {
        Gimbal_EnterFault(fault);
        return;
    }

    if (s_status.state == GIMBAL_STATE_ARMING)
    {
        /* A1=0 既保持零转矩，也让两台电机开始连续返回状态2。 */
        (void)Gimbal_SendAxisCurrent(&s_pitch_axis, 0.0f);
        (void)Gimbal_SendAxisCurrent(&s_yaw_axis, 0.0f);
        if ((now - s_arming_started_tick) >= GIMBAL_ARMING_DELAY_MS)
        {
            s_status.state = GIMBAL_STATE_ARMED;
        }
        return;
    }

    float dt_s = imu.runtime.dt_s;
    if ((!isfinite(dt_s)) || (dt_s <= 0.0f) || (dt_s > 0.005f))
    {
        dt_s = 0.001f;
    }

    Gimbal_UpdateAxis(&s_pitch_axis,
                      imu.attitude.pitch_deg,
                      imu.attitude.pitch_rate_deg_s,
                      command.pitch_rate_command_deg_s,
                      dt_s,
                      &pitch_feedback);
    Gimbal_UpdateAxis(&s_yaw_axis,
                      imu.attitude.yaw_total_deg,
                      imu.attitude.yaw_rate_deg_s,
                      command.yaw_rate_command_deg_s,
                      dt_s,
                      &yaw_feedback);

    if ((s_pitch_axis.consecutive_tx_failures >= 5U) ||
        (s_yaw_axis.consecutive_tx_failures >= 5U))
    {
        Gimbal_EnterFault(GIMBAL_FAULT_CAN_TX);
        return;
    }

    s_status.pitch_target_deg = s_pitch_axis.target_angle_deg;
    s_status.yaw_target_deg = s_yaw_axis.target_angle_deg;
    s_status.pitch_target_rate_deg_s = s_pitch_axis.target_rate_deg_s;
    s_status.yaw_target_rate_deg_s = s_yaw_axis.target_rate_deg_s;
    s_status.pitch_encoder_relative_deg = pitch_relative;
    s_status.yaw_encoder_relative_deg = yaw_relative;
    s_status.pitch_iq_command = s_pitch_axis.iq_command;
    s_status.yaw_iq_command = s_yaw_axis.iq_command;
}

uint8_t Gimbal_GetStatusSnapshot(Gimbal_Status_t *snapshot)
{
    if (snapshot == NULL)
    {
        return 0U;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(snapshot, &s_status, sizeof(*snapshot));
    __set_PRIMASK(primask);
    return 1U;
}
