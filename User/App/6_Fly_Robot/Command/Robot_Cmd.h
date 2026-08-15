#ifndef H7_FRAMEWORK_FLY_ROBOT_CMD_H
#define H7_FRAMEWORK_FLY_ROBOT_CMD_H

#include <stdint.h>

typedef struct
{
    float pitch_rate_command_deg_s;
    float yaw_rate_command_deg_s;
    int16_t pitch_channel;
    int16_t yaw_channel;
    int16_t arm_channel;
    uint32_t update_tick;
    uint8_t valid;
    uint8_t arm_request;
} Gimbal_Command_t;

void Robot_Cmd_Init(void);
uint8_t Robot_Cmd_GetSnapshot(Gimbal_Command_t *snapshot);
void Command_Task(void *argument);

#endif /* H7_FRAMEWORK_FLY_ROBOT_CMD_H */
