#ifndef H7_FRAMEWORK_FLY_ROBOT_IMU_TASK_H
#define H7_FRAMEWORK_FLY_ROBOT_IMU_TASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float gyro_raw_rad_s[3];
    float gyro_corrected_rad_s[3];
    float accel_m_s2[3];
    float temperature_c;
} IMU_Measurement_t;

typedef struct
{
    float dt_s;
    uint32_t sample_count;
} IMU_RuntimeInfo_t;

typedef struct
{
    float gyro_bias_rad_s[3];
    uint16_t sample_count;
} IMU_GyroCalibration_t;

typedef struct
{
    float pitch_deg;
    float yaw_deg;
    float yaw_total_deg;
    float pitch_rate_deg_s;
    float yaw_rate_deg_s;
} IMU_Attitude_t;

typedef enum
{
    IMU_STATE_UNINITIALIZED = 0,
    IMU_STATE_WAIT_TEMPERATURE,
    IMU_STATE_GYRO_CALIBRATION,
    IMU_STATE_RUNNING,
    IMU_STATE_ERROR
} IMU_State_e;

typedef struct
{
    uint8_t init_result;
    uint8_t data_valid;
    IMU_State_e state;
    float heater_output;
    uint16_t invalid_sample_count;
} IMU_Status_t;

typedef struct
{
    IMU_Measurement_t measurement;
    IMU_RuntimeInfo_t runtime;
    IMU_GyroCalibration_t calibration;
    IMU_Attitude_t attitude;
    IMU_Status_t status;
} IMU_Data_t;

uint8_t IMU_Init(void);
void IMU_Update(void);
const IMU_Data_t *IMU_GetData(void);
uint8_t IMU_GetSnapshot(IMU_Data_t *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* H7_FRAMEWORK_FLY_ROBOT_IMU_TASK_H */
