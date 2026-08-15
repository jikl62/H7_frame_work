#include "IMU_Task.h"

#include <math.h>
#include <string.h>

#include "BMI088.h"
#include "BSP_DWT.h"
#include "BSP_TIM.h"
#include "Classic_Control.h"
#include "Gimbal_Config.h"
#include "VQF_filter.h"
#include "tim.h"

#define IMU_AXIS_COUNT                         3U
#define IMU_GYRO_CALIBRATION_SAMPLE_COUNT      1000U
#define IMU_STATIONARY_GYRO_LIMIT_RAD_S        0.03f
#define IMU_GRAVITY_MPS2                       9.80665f
#define IMU_STATIONARY_ACCEL_MIN_RATIO         0.85f
#define IMU_STATIONARY_ACCEL_MAX_RATIO         1.15f
#define IMU_RAD_TO_DEG                         57.295779513f
#define IMU_TARGET_TEMPERATURE_C               40.0f
#define IMU_CALIBRATION_MIN_TEMPERATURE_C      38.0f
#define IMU_TEMPERATURE_STABLE_SAMPLES         500U
#define IMU_HEATER_UPDATE_DIVIDER              10U
#define IMU_HEATER_MAX_COMPARE                 800.0f
#define IMU_HEATER_OVERTEMPERATURE_C           55.0f
#define IMU_INVALID_SAMPLE_LIMIT               10U

_Static_assert(GIMBAL_PITCH_GYRO_AXIS < IMU_AXIS_COUNT,
               "Pitch gyro axis is invalid");
_Static_assert(GIMBAL_YAW_GYRO_AXIS < IMU_AXIS_COUNT,
               "Yaw gyro axis is invalid");

typedef struct
{
    uint32_t last_cycle_count;
    uint8_t timing_ready;
    float gyro_sum_rad_s[IMU_AXIS_COUNT];
    uint8_t attitude_initialized;
    uint16_t temperature_stable_samples;
    uint8_t heater_divider;
    PID_t heater_pid;
    BSP_PWM_t heater_pwm;
} IMU_PrivateContext_t;

static IMU_Data_t s_imu_data;
static IMU_PrivateContext_t s_imu_context;

/* logical X=physical Y, logical Y=-physical X, logical Z=physical Z。 */
static const float s_axis_map[IMU_AXIS_COUNT][IMU_AXIS_COUNT] = {
    {GIMBAL_IMU_MAP_00, GIMBAL_IMU_MAP_01, GIMBAL_IMU_MAP_02},
    {GIMBAL_IMU_MAP_10, GIMBAL_IMU_MAP_11, GIMBAL_IMU_MAP_12},
    {GIMBAL_IMU_MAP_20, GIMBAL_IMU_MAP_21, GIMBAL_IMU_MAP_22}
};

static void IMU_SetHeater(float compare)
{
    if (compare < 0.0f)
    {
        compare = 0.0f;
    }
    else if (compare > IMU_HEATER_MAX_COMPARE)
    {
        compare = IMU_HEATER_MAX_COMPARE;
    }

    s_imu_data.status.heater_output = compare;
    BSP_PWM_Set_Compare(&s_imu_context.heater_pwm, (uint32_t)compare);
}

static void IMU_InitHeater(void)
{
    s_imu_context.heater_pwm.htim = &htim8;
    s_imu_context.heater_pwm.channel = TIM_CHANNEL_3;
    s_imu_context.heater_pwm.type = PWM_CHANNEL_COMP;

    float gains[3] = {130.0f, 0.20f, 0.0f};
    PID_Init(&s_imu_context.heater_pid,
             IMU_HEATER_MAX_COMPARE,
             250.0f,
             gains,
             7.5f,
             0.0f,
             0.0f,
             0.0f,
             0U,
             Integral_Limit | Trapezoid_Intergral |
             ChangingIntegrationRate);
    (void)PID_Clear(&s_imu_context.heater_pid);
    BSP_PWM_Start(&s_imu_context.heater_pwm);
    IMU_SetHeater(0.0f);
}

static void IMU_UpdateHeater(void)
{
    if (++s_imu_context.heater_divider < IMU_HEATER_UPDATE_DIVIDER)
    {
        return;
    }
    s_imu_context.heater_divider = 0U;

    const float temperature = s_imu_data.measurement.temperature_c;
    if ((!isfinite(temperature)) ||
        (temperature >= IMU_HEATER_OVERTEMPERATURE_C) ||
        (s_imu_data.status.state == IMU_STATE_ERROR))
    {
        (void)PID_Clear(&s_imu_context.heater_pid);
        IMU_SetHeater(0.0f);
        return;
    }

    if ((IMU_TARGET_TEMPERATURE_C - temperature) > 10.0f)
    {
        (void)PID_Clear(&s_imu_context.heater_pid);
        IMU_SetHeater(IMU_HEATER_MAX_COMPARE);
        return;
    }

    IMU_SetHeater(PID_Calculate(&s_imu_context.heater_pid,
                                temperature,
                                IMU_TARGET_TEMPERATURE_C));
}

static void IMU_ResetGyroCalibration(void)
{
    s_imu_data.calibration.sample_count = 0U;
    memset(s_imu_context.gyro_sum_rad_s,
           0,
           sizeof(s_imu_context.gyro_sum_rad_s));
    memset(s_imu_data.calibration.gyro_bias_rad_s,
           0,
           sizeof(s_imu_data.calibration.gyro_bias_rad_s));
    memset(s_imu_data.measurement.gyro_corrected_rad_s,
           0,
           sizeof(s_imu_data.measurement.gyro_corrected_rad_s));
}

static uint8_t IMU_IsMeasurementValid(void)
{
    const IMU_Measurement_t *measurement = &s_imu_data.measurement;
    if ((!isfinite(measurement->temperature_c)) ||
        (measurement->temperature_c < -40.0f) ||
        (measurement->temperature_c > 100.0f))
    {
        return 0U;
    }

    float accel_norm_sq = 0.0f;
    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; axis++)
    {
        if ((!isfinite(measurement->gyro_raw_rad_s[axis])) ||
            (!isfinite(measurement->accel_m_s2[axis])))
        {
            return 0U;
        }
        accel_norm_sq += measurement->accel_m_s2[axis] *
                         measurement->accel_m_s2[axis];
    }

    /* 全零通常意味着 SPI 链路失效。 */
    return (accel_norm_sq > 0.25f) ? 1U : 0U;
}

static uint8_t IMU_IsStationary(void)
{
    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; axis++)
    {
        if (fabsf(s_imu_data.measurement.gyro_raw_rad_s[axis]) >
            IMU_STATIONARY_GYRO_LIMIT_RAD_S)
        {
            return 0U;
        }
    }

    const float ax = s_imu_data.measurement.accel_m_s2[0];
    const float ay = s_imu_data.measurement.accel_m_s2[1];
    const float az = s_imu_data.measurement.accel_m_s2[2];
    const float norm_sq = ax * ax + ay * ay + az * az;
    const float min_accel = IMU_GRAVITY_MPS2 *
                            IMU_STATIONARY_ACCEL_MIN_RATIO;
    const float max_accel = IMU_GRAVITY_MPS2 *
                            IMU_STATIONARY_ACCEL_MAX_RATIO;

    return ((norm_sq >= min_accel * min_accel) &&
            (norm_sq <= max_accel * max_accel)) ? 1U : 0U;
}

static void IMU_UpdateStartupState(void)
{
    if (s_imu_data.status.state == IMU_STATE_WAIT_TEMPERATURE)
    {
        if (s_imu_data.measurement.temperature_c >=
            IMU_CALIBRATION_MIN_TEMPERATURE_C)
        {
            if (++s_imu_context.temperature_stable_samples >=
                IMU_TEMPERATURE_STABLE_SAMPLES)
            {
                IMU_ResetGyroCalibration();
                s_imu_data.status.state = IMU_STATE_GYRO_CALIBRATION;
            }
        }
        else
        {
            s_imu_context.temperature_stable_samples = 0U;
        }
        return;
    }

    if (s_imu_data.status.state != IMU_STATE_GYRO_CALIBRATION)
    {
        return;
    }

    if (IMU_IsStationary() == 0U)
    {
        IMU_ResetGyroCalibration();
        return;
    }

    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; axis++)
    {
        s_imu_context.gyro_sum_rad_s[axis] +=
            s_imu_data.measurement.gyro_raw_rad_s[axis];
    }
    s_imu_data.calibration.sample_count++;

    if (s_imu_data.calibration.sample_count >=
        IMU_GYRO_CALIBRATION_SAMPLE_COUNT)
    {
        const float count = (float)s_imu_data.calibration.sample_count;
        for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; axis++)
        {
            s_imu_data.calibration.gyro_bias_rad_s[axis] =
                s_imu_context.gyro_sum_rad_s[axis] / count;
        }
        s_imu_data.status.state = IMU_STATE_RUNNING;
    }
}

static void IMU_UpdateCorrectedGyro(void)
{
    for (uint8_t axis = 0U; axis < IMU_AXIS_COUNT; axis++)
    {
        s_imu_data.measurement.gyro_corrected_rad_s[axis] =
            (s_imu_data.status.state == IMU_STATE_RUNNING) ?
            (s_imu_data.measurement.gyro_raw_rad_s[axis] -
             s_imu_data.calibration.gyro_bias_rad_s[axis]) : 0.0f;
    }
}

static void IMU_UpdateAttitude(void)
{
    if (s_imu_data.status.state != IMU_STATE_RUNNING)
    {
        return;
    }

    if (s_imu_context.attitude_initialized == 0U)
    {
        vqf_init(&vqf_filter, 0.001f);
        s_imu_context.attitude_initialized = 1U;
    }

    vqf_update(
        &vqf_filter,
        s_imu_data.measurement.gyro_corrected_rad_s[0],
        s_imu_data.measurement.gyro_corrected_rad_s[1],
        s_imu_data.measurement.gyro_corrected_rad_s[2],
        s_imu_data.measurement.accel_m_s2[0],
        s_imu_data.measurement.accel_m_s2[1],
        s_imu_data.measurement.accel_m_s2[2]);
    vqf_output(&vqf_filter);

    s_imu_data.attitude.pitch_deg = vqf_filter.pitch;
    s_imu_data.attitude.yaw_deg = vqf_filter.yaw;
    s_imu_data.attitude.yaw_total_deg = vqf_filter.YawTotalAngle;
    s_imu_data.attitude.pitch_rate_deg_s =
        GIMBAL_PITCH_GYRO_SIGN *
        s_imu_data.measurement
            .gyro_corrected_rad_s[GIMBAL_PITCH_GYRO_AXIS] *
        IMU_RAD_TO_DEG;
    s_imu_data.attitude.yaw_rate_deg_s =
        GIMBAL_YAW_GYRO_SIGN *
        s_imu_data.measurement
            .gyro_corrected_rad_s[GIMBAL_YAW_GYRO_AXIS] *
        IMU_RAD_TO_DEG;
}

uint8_t IMU_Init(void)
{
    memset(&s_imu_data, 0, sizeof(s_imu_data));
    memset(&s_imu_context, 0, sizeof(s_imu_context));
    s_imu_data.status.init_result = 0xFFU;
    s_imu_data.status.state = IMU_STATE_UNINITIALIZED;

    s_imu_data.status.init_result = BMI088_Init();
    if (s_imu_data.status.init_result != 0U)
    {
        s_imu_data.status.state = IMU_STATE_ERROR;
        return s_imu_data.status.init_result;
    }

    IMU_InitHeater();
    s_imu_data.status.state = IMU_STATE_WAIT_TEMPERATURE;
    s_imu_context.last_cycle_count = DWT->CYCCNT;
    return 0U;
}

void IMU_Update(void)
{
    if ((s_imu_data.status.init_result != 0U) ||
        (s_imu_data.status.state == IMU_STATE_ERROR))
    {
        return;
    }

    float physical_gyro[IMU_AXIS_COUNT];
    float physical_accel[IMU_AXIS_COUNT];
    float temperature = 0.0f;
    BMI088_read(physical_gyro, physical_accel, &temperature);

    for (uint8_t logical = 0U; logical < IMU_AXIS_COUNT; logical++)
    {
        float gyro = 0.0f;
        float accel = 0.0f;
        for (uint8_t physical = 0U; physical < IMU_AXIS_COUNT; physical++)
        {
            gyro += s_axis_map[logical][physical] * physical_gyro[physical];
            accel += s_axis_map[logical][physical] * physical_accel[physical];
        }
        s_imu_data.measurement.gyro_raw_rad_s[logical] = gyro;
        s_imu_data.measurement.accel_m_s2[logical] = accel;
    }
    s_imu_data.measurement.temperature_c = temperature;

    if (IMU_IsMeasurementValid() == 0U)
    {
        s_imu_data.status.data_valid = 0U;
        if (++s_imu_data.status.invalid_sample_count >=
            IMU_INVALID_SAMPLE_LIMIT)
        {
            s_imu_data.status.state = IMU_STATE_ERROR;
            IMU_SetHeater(0.0f);
        }
        return;
    }

    s_imu_data.status.invalid_sample_count = 0U;
    s_imu_data.status.data_valid = 1U;

    const float measured_dt = DWT_GetDeltaT(&s_imu_context.last_cycle_count);
    if (s_imu_context.timing_ready == 0U)
    {
        s_imu_context.timing_ready = 1U;
        s_imu_data.runtime.dt_s = 0.001f;
    }
    else
    {
        s_imu_data.runtime.dt_s =
            ((measured_dt > 0.0f) && (measured_dt < 0.01f)) ?
            measured_dt : 0.001f;
    }

    IMU_UpdateHeater();
    IMU_UpdateStartupState();
    IMU_UpdateCorrectedGyro();
    IMU_UpdateAttitude();
    s_imu_data.runtime.sample_count++;
}

const IMU_Data_t *IMU_GetData(void)
{
    return &s_imu_data;
}

uint8_t IMU_GetSnapshot(IMU_Data_t *snapshot)
{
    if (snapshot == NULL)
    {
        return 0U;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(snapshot, &s_imu_data, sizeof(*snapshot));
    __set_PRIMASK(primask);
    return 1U;
}
