#ifndef H7_FRAMEWORK_FLY_GIMBAL_CONFIG_H
#define H7_FRAMEWORK_FLY_GIMBAL_CONFIG_H

/*
 * 双轴云台的实机配置集中在本文件。
 * 方向不正确时只修改 *_SIGN，禁止在控制算法中临时增加负号。
 */

/* 两台 MF9025V2 共用 FDCAN1，协议标准帧 ID = 0x140 + motor_id。 */
#define GIMBAL_YAW_MOTOR_ID                 1U
#define GIMBAL_PITCH_MOTOR_ID               2U

/* 电机正电流产生逻辑正方向运动时取 +1，否则取 -1。 */
#define GIMBAL_PITCH_MOTOR_SIGN             1.0f
#define GIMBAL_YAW_MOTOR_SIGN               1.0f

/*
 * BMI088 到云台逻辑坐标系：
 * logical X = physical Y, logical Y = -physical X, logical Z = physical Z。
 * 若主控安装方向不同，只修改下面的 3x3 正交矩阵。
 */
#define GIMBAL_IMU_MAP_00                    0.0f
#define GIMBAL_IMU_MAP_01                    1.0f
#define GIMBAL_IMU_MAP_02                    0.0f
#define GIMBAL_IMU_MAP_10                   -1.0f
#define GIMBAL_IMU_MAP_11                    0.0f
#define GIMBAL_IMU_MAP_12                    0.0f
#define GIMBAL_IMU_MAP_20                    0.0f
#define GIMBAL_IMU_MAP_21                    0.0f
#define GIMBAL_IMU_MAP_22                    1.0f
#define GIMBAL_PITCH_GYRO_AXIS              1U
#define GIMBAL_YAW_GYRO_AXIS                2U
#define GIMBAL_PITCH_GYRO_SIGN              1.0f
#define GIMBAL_YAW_GYRO_SIGN                1.0f

/* ET08A/RF206S 的 W.BUS(S.BUS) 通道，宏使用从 0 开始的数组下标。 */
#define GIMBAL_REMOTE_YAW_CHANNEL           0U  /* CH1 */
#define GIMBAL_REMOTE_PITCH_CHANNEL         1U  /* CH2 */
#define GIMBAL_REMOTE_ARM_CHANNEL           4U  /* CH5 三段开关 */
#define GIMBAL_REMOTE_YAW_SIGN              1.0f
#define GIMBAL_REMOTE_PITCH_SIGN           -1.0f

#define GIMBAL_REMOTE_CENTER                0.0f
#define GIMBAL_REMOTE_SPAN                  820.0f
#define GIMBAL_REMOTE_DEADBAND              35.0f
#define GIMBAL_REMOTE_ARM_THRESHOLD         300
#define GIMBAL_REMOTE_TIMEOUT_MS            50U

/* 摇杆最大目标角速度。摇杆回中后目标惯性角保持不变，实现自稳。 */
#define GIMBAL_PITCH_COMMAND_RATE_DPS       90.0f
#define GIMBAL_YAW_COMMAND_RATE_DPS         120.0f

/* 以上电解锁位置为零点的目标角和电机机械软限位。 */
#define GIMBAL_PITCH_TARGET_LIMIT_DEG       40.0f
#define GIMBAL_YAW_TARGET_LIMIT_DEG         150.0f
#define GIMBAL_PITCH_ENCODER_LIMIT_DEG      45.0f
#define GIMBAL_YAW_ENCODER_LIMIT_DEG        160.0f
#define GIMBAL_LIMIT_FAULT_MARGIN_DEG       5.0f

/* 外角度环输出限幅（deg/s）和内角速度环 A1 电流原始值限幅。 */
#define GIMBAL_PITCH_RATE_LIMIT_DPS         180.0f
#define GIMBAL_YAW_RATE_LIMIT_DPS           220.0f
#define GIMBAL_PITCH_IQ_LIMIT               250.0f
#define GIMBAL_YAW_IQ_LIMIT                 250.0f

/*
 * 保守的首次上机参数。Classic_Control 的 PID 以固定周期差分形式运行，
 * 因而 Ki 是“每次调用”的积分增益。必须在限流、悬空条件下逐轴整定。
 */
#define GIMBAL_PITCH_ANGLE_KP               6.0f
#define GIMBAL_PITCH_ANGLE_KI               0.0f
#define GIMBAL_PITCH_ANGLE_KD               0.0f
#define GIMBAL_PITCH_RATE_KP                1.20f
#define GIMBAL_PITCH_RATE_KI                0.004f
#define GIMBAL_PITCH_RATE_KD                0.0f

#define GIMBAL_YAW_ANGLE_KP                 5.0f
#define GIMBAL_YAW_ANGLE_KI                 0.0f
#define GIMBAL_YAW_ANGLE_KD                 0.0f
#define GIMBAL_YAW_RATE_KP                  1.00f
#define GIMBAL_YAW_RATE_KI                  0.003f
#define GIMBAL_YAW_RATE_KD                  0.0f

#define GIMBAL_MOTOR_FEEDBACK_TIMEOUT_MS    30U
#define GIMBAL_MOTOR_POLL_PERIOD_MS         10U
#define GIMBAL_MOTOR_MAX_TEMPERATURE_C      70U
#define GIMBAL_ARMING_DELAY_MS              50U

#endif /* H7_FRAMEWORK_FLY_GIMBAL_CONFIG_H */
