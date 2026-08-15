#include "Robot_Cmd.h"

#include <math.h>
#include <string.h>

#include "Gimbal_Config.h"
#include "Robot_Config.h"
#include "SBUS.h"
#include "cmsis_os2.h"

static Gimbal_Command_t s_gimbal_command;

static float Robot_Cmd_NormalizeChannel(int16_t channel)
{
    float value = (float)channel - GIMBAL_REMOTE_CENTER;
    const float magnitude = fabsf(value);

    if (magnitude <= GIMBAL_REMOTE_DEADBAND)
    {
        return 0.0f;
    }

    value = copysignf(
        (magnitude - GIMBAL_REMOTE_DEADBAND) /
        (GIMBAL_REMOTE_SPAN - GIMBAL_REMOTE_DEADBAND),
        value);

    if (value > 1.0f)
    {
        value = 1.0f;
    }
    else if (value < -1.0f)
    {
        value = -1.0f;
    }
    return value;
}

void Robot_Cmd_Init(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memset(&s_gimbal_command, 0, sizeof(s_gimbal_command));
    __set_PRIMASK(primask);
}

uint8_t Robot_Cmd_GetSnapshot(Gimbal_Command_t *snapshot)
{
    if (snapshot == NULL)
    {
        return 0U;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(snapshot, &s_gimbal_command, sizeof(*snapshot));
    __set_PRIMASK(primask);
    return 1U;
}

void Command_Task(void *argument)
{
    (void)argument;
    uint8_t disarmed_switch_seen = 0U;
    uint32_t next_wakeup_tick = osKernelGetTickCount();

    for (;;)
    {
        SBUS_DATA_typedef remote_snapshot;
        Gimbal_Command_t command = {0};
        (void)SBUS_GetSnapshot(&gimbal_remote, &remote_snapshot);

        command.update_tick = HAL_GetTick();
        command.valid = SBUS_IsOnline(
            &remote_snapshot,
            GIMBAL_REMOTE_TIMEOUT_MS);

        if (command.valid != 0U)
        {
            command.yaw_channel =
                remote_snapshot.CH[GIMBAL_REMOTE_YAW_CHANNEL];
            command.pitch_channel =
                remote_snapshot.CH[GIMBAL_REMOTE_PITCH_CHANNEL];
            command.arm_channel =
                remote_snapshot.CH[GIMBAL_REMOTE_ARM_CHANNEL];

            command.yaw_rate_command_deg_s =
                GIMBAL_REMOTE_YAW_SIGN *
                Robot_Cmd_NormalizeChannel(command.yaw_channel) *
                GIMBAL_YAW_COMMAND_RATE_DPS;
            command.pitch_rate_command_deg_s =
                GIMBAL_REMOTE_PITCH_SIGN *
                Robot_Cmd_NormalizeChannel(command.pitch_channel) *
                GIMBAL_PITCH_COMMAND_RATE_DPS;

            if (command.arm_channel <= GIMBAL_REMOTE_ARM_THRESHOLD)
            {
                disarmed_switch_seen = 1U;
            }
            else if (disarmed_switch_seen != 0U)
            {
                command.arm_request = 1U;
            }
        }
        else
        {
            /* 掉线恢复后必须把 CH5 拨回关闭位，再允许重新解锁。 */
            disarmed_switch_seen = 0U;
        }

        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        s_gimbal_command = command;
        __set_PRIMASK(primask);

        next_wakeup_tick += 5U;
        (void)osDelayUntil(next_wakeup_tick);
    }
}
