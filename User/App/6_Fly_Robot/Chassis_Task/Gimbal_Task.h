#ifndef H7_FRAMEWORK_GIMBAL_TASK_H
#define H7_FRAMEWORK_GIMBAL_TASK_H

#include <stdint.h>

typedef enum
{
    GIMBAL_STATE_DISARMED = 0,
    GIMBAL_STATE_ARMING,
    GIMBAL_STATE_ARMED,
    GIMBAL_STATE_FAULT
} Gimbal_State_e;

typedef enum
{
    GIMBAL_FAULT_NONE = 0U,
    GIMBAL_FAULT_REMOTE = (1U << 0),
    GIMBAL_FAULT_IMU = (1U << 1),
    GIMBAL_FAULT_PITCH_MOTOR = (1U << 2),
    GIMBAL_FAULT_YAW_MOTOR = (1U << 3),
    GIMBAL_FAULT_LIMIT = (1U << 4),
    GIMBAL_FAULT_TEMPERATURE = (1U << 5),
    GIMBAL_FAULT_CAN_TX = (1U << 6)
} Gimbal_Fault_e;

typedef struct
{
    Gimbal_State_e state;
    uint32_t fault_flags;
    float pitch_target_deg;
    float yaw_target_deg;
    float pitch_feedback_deg;
    float yaw_feedback_deg;
    float pitch_target_rate_deg_s;
    float yaw_target_rate_deg_s;
    float pitch_encoder_relative_deg;
    float yaw_encoder_relative_deg;
    int16_t pitch_iq_command;
    int16_t yaw_iq_command;
} Gimbal_Status_t;

void Gimbal_Init(void);
void Gimbal_Update(void);
uint8_t Gimbal_GetStatusSnapshot(Gimbal_Status_t *snapshot);

#endif /* H7_FRAMEWORK_GIMBAL_TASK_H */
