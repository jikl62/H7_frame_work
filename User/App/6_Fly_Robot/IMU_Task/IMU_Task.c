#include "IMU_Task.h"

#include <string.h>

#include "BMI088.h"
#include "BSP_DWT.h"
#include "QuaternionEKF.h"

#define IMU_READY_TEMPERATURE_C     30.0f
/**
 * @brief 三轴数据数量
 */
#define IMU_AXIS_COUNT                         3U

/**
 * @brief 启动零漂校准需要的连续静止样本数
 *
 * 当前IMU周期为1kHz，因此1000帧约对应1秒。
 */
#define IMU_GYRO_CALIBRATION_SAMPLE_COUNT      1000U

/**
 * @brief 静止判断允许的最大单轴角速度，单位：rad/s
 *
 * 暂时沿用原Keil工程参数。
 */
#define IMU_STATIONARY_GYRO_LIMIT_RAD_S        0.03f

/**
 * @brief 标准重力加速度，单位：m/s²
 */
#define IMU_GRAVITY_MPS2                       9.80665f

/**
 * @brief 静止判断时允许的加速度模长范围
 *
 * 当前采用0.85g～1.15g，用于排除明显运动状态。
 */
#define IMU_STATIONARY_ACCEL_MIN_RATIO         0.85f
#define IMU_STATIONARY_ACCEL_MAX_RATIO         1.15f

/**
 * @brief 弧度转换为角度
 */
#define IMU_RAD_TO_DEG                     57.295779513f

/**
 * @brief 云台Pitch和Yaw所对应的BMI088陀螺仪轴
 *
 * 暂时沿用原Keil工程：
 * Pitch使用gyro[1]
 * Yaw使用gyro[2]
 */
#define IMU_GIMBAL_PITCH_GYRO_AXIS         1U
#define IMU_GIMBAL_YAW_GYRO_AXIS           2U

/**
 * @brief 云台角速度方向系数
 *
 * 实机测试发现方向相反时，只修改这里，
 * 不要在PID和任务代码中到处添加负号。
 */
#define IMU_GIMBAL_PITCH_GYRO_SIGN         1.0f
#define IMU_GIMBAL_YAW_GYRO_SIGN           1.0f

_Static_assert(
    IMU_GIMBAL_PITCH_GYRO_AXIS < IMU_AXIS_COUNT,
    "Pitch gyro axis is invalid"
);

_Static_assert(
    IMU_GIMBAL_YAW_GYRO_AXIS < IMU_AXIS_COUNT,
    "Yaw gyro axis is invalid"
);



/**
 * @brief IMU模块私有运行上下文
 *
 * 这个结构体只服务于IMU模块内部实现，
 * 不应该暴露给Command、Gimbal或其他模块。
 */
typedef struct
{
    /**
     * 上一次更新时间对应的DWT周期计数值
     */
    uint32_t last_cycle_count;

    /**
     * 是否已经建立有效的时间参考
     *
     * 第一次更新时没有上一帧，因此第一次dt无效。
     */
    uint8_t timing_ready;
    /**
        * 启动零漂校准期间的三轴角速度累加值
        *
        * 仅用于求平均，不对模块外公开。
        */
    float gyro_sum_rad_s[IMU_AXIS_COUNT];

    uint8_t attitude_initialized;


} IMU_PrivateContext_t;


/**
 * @brief IMU模块对外数据
 *
 * static表示该对象只在当前.c文件内可见，
 * 不污染整个工程的全局符号空间。
 */
static IMU_Data_t s_imu_data;


/**
 * @brief IMU模块私有运行上下文
 */
static IMU_PrivateContext_t s_imu_context;


/**
 * @brief 清空IMU模块状态
 *
 * 这是模块内部函数，不对外暴露。
 */
static void IMU_ResetState(void)
{
    memset(&s_imu_data, 0, sizeof(s_imu_data));
    memset(&s_imu_context, 0, sizeof(s_imu_context));

    /*
     * 0xFF明确表示“尚未执行初始化”。
     */
    s_imu_data.status.init_result = 0xFFU;
    s_imu_data.status.state=IMU_STATE_UNINITIALIZED;
}



/**
 * @brief 根据BMI088温度更新IMU启动阶段
 *
 * 当前只负责从：
 *
 * IMU_STATE_WAIT_TEMPERATURE
 *
 * 转换到：
 *
 * IMU_STATE_GYRO_CALIBRATION
 *
 * 不在这里执行零漂采样。
 */

static void IMU_UpdateTemperatureState(void){
    /*
     * 只有等待温度阶段才执行判断。
     *
     * 一旦进入零漂校准，就不会因为温度轻微下降
     * 而反复切换状态。
     */
    if (s_imu_data.status.state!=IMU_STATE_WAIT_TEMPERATURE)
    {
        return;
    }
    if (s_imu_data.measurement.temperature_c >=
         IMU_READY_TEMPERATURE_C)
    {
        s_imu_data.status.state =
            IMU_STATE_GYRO_CALIBRATION;
    }

}
/**
 * @brief 清空当前陀螺仪零漂校准过程
 *
 * 设备在校准期间发生运动时调用。
 * 状态仍保持IMU_STATE_GYRO_CALIBRATION，
 * 等设备重新静止后从第一个样本重新开始。
 */
static void IMU_ResetGyroCalibration(void)
{
    s_imu_data.calibration.sample_count =0U;

    for (uint8_t axis=0U;axis <IMU_AXIS_COUNT;axis++)
    {
        s_imu_context.gyro_sum_rad_s[axis] = 0.0f;

        s_imu_data.calibration.gyro_bias_rad_s[axis] = 0.0f;

        s_imu_data.measurement.gyro_corrected_rad_s[axis] = 0.0f;

    }
}

/**
 * @brief 判断BMI088当前是否处于静止状态
 *
 * 判断条件：
 * 1. 三轴角速度均没有明显运动；
 * 2. 加速度模长接近1g。
 *
 * @return 1：认为静止
 * @return 0：认为存在运动或明显振动
 */
static uint8_t IMU_IsStationary(void)
{
    /*
     * 先检查三轴陀螺仪。
     *
     * 此时还没有零漂结果，因此必须使用原始角速度。
     */
    for (uint8_t axis=0U;axis <IMU_AXIS_COUNT;axis++)
    {
        const float gyro =s_imu_data.measurement.gyro_raw_rad_s[axis];

        if ((gyro > IMU_STATIONARY_GYRO_LIMIT_RAD_S)||(gyro< -IMU_STATIONARY_GYRO_LIMIT_RAD_S))
        {
            return 0U;
        }
    }
    /*
 * 再检查加速度模长。
 *
 * 使用平方值比较，避免不必要的sqrtf()运算。
 */
    const float ax =s_imu_data.measurement.accel_m_s2[0];

    const float ay =s_imu_data.measurement.accel_m_s2[1];

    const float az =s_imu_data.measurement.accel_m_s2[2];

    const float accel_norm_sq =ax*ax+ay*ay+az*az;

    const float accel_min =IMU_GRAVITY_MPS2*IMU_STATIONARY_ACCEL_MIN_RATIO;

    const float accel_max =IMU_GRAVITY_MPS2*IMU_STATIONARY_ACCEL_MAX_RATIO;

    const float accel_min_sq =accel_min*accel_min;

    const float accel_max_sq =accel_max*accel_max;

    if ((accel_norm_sq<accel_min_sq)||(accel_norm_sq>accel_max_sq))
    {
        return 0U;
    }
    return 1U;
}
/**
 * @brief 处理陀螺仪启动校准和零漂修正
 */
static void IMU_ProcessGyroscope(void)
{
    /*
     * 阶段一：启动零漂校准。
     */
    if (s_imu_data.status.state ==IMU_STATE_GYRO_CALIBRATION)
    {/*
         * 校准过程中一旦检测到运动，
         * 放弃此前样本并重新开始。
         */
        if (IMU_IsStationary()==0U)
        {
            IMU_ResetGyroCalibration();
            return;
        }

        /**
          累加当前静止样本。
         **/
        for (uint8_t axis = 0U;axis <IMU_AXIS_COUNT;axis++)
        {
        s_imu_context.gyro_sum_rad_s[axis]+=s_imu_data.measurement.gyro_raw_rad_s[axis];
        }
        s_imu_data.calibration.sample_count++;
        /*
         * 获得足够样本后计算三轴平均零偏。
         */
        if (s_imu_data.calibration.sample_count >=IMU_GYRO_CALIBRATION_SAMPLE_COUNT)
        {
            const float sample_count =(float)s_imu_data.calibration.sample_count;
        for (uint8_t axis=0U;axis <IMU_AXIS_COUNT;axis++)
        {
            s_imu_data.calibration.gyro_bias_rad_s[axis] = s_imu_context.gyro_sum_rad_s[axis] /sample_count;
        }
            /*
     * 零漂校准结束。
     *
     * 当前RUNNING表示IMU原始数据和零漂修正已经可用；
     * 姿态解算将在下一阶段加入。
     */
            s_imu_data.status.state =IMU_STATE_RUNNING;
        }
    }

    /*
     * 阶段二：输出减去零漂后的角速度。
     */
    if (s_imu_data.status.state ==
        IMU_STATE_RUNNING)
    {
        for (uint8_t axis = 0U;
             axis < IMU_AXIS_COUNT;
             axis++)
        {
            s_imu_data.measurement
                .gyro_corrected_rad_s[axis] =
                s_imu_data.measurement
                    .gyro_raw_rad_s[axis] -
                s_imu_data.calibration
                    .gyro_bias_rad_s[axis];
        }
    }
    else
    {
        /*
         * 零漂完成前，不向后续云台控制提供未修正角速度。
         */
        for (uint8_t axis = 0U;
             axis < IMU_AXIS_COUNT;
             axis++)
        {
            s_imu_data.measurement
                .gyro_corrected_rad_s[axis] =
                0.0f;
        }
    }
}

/**
 * @brief 更新双轴云台姿态
 *
 * 只有陀螺仪启动零漂校准完成后，才允许运行EKF。
 */

static void IMU_UpdateAttitude(void)
{
    /*
    * 零漂尚未完成时，不执行姿态解算。
    */
    if (s_imu_data.status.state != IMU_STATE_RUNNING)
    {
        return ;
    }
    /*
     * QuaternionEKF内部会通过pvPortMalloc申请矩阵内存，
     * 所以只初始化一次。
     *
     * 参数与原Keil飞行机器人工程保持一致：
     * Q1     = 10
     * Q2     = 0.001
     * R      = 10000000
     * lambda = 1
     * dt     = 0.001 s
     * lpf    = 0
     */
    if (s_imu_context.attitude_initialized == 0U)
    {
        IMU_QuaternionEKF_Init(10.0f,0.001f,10000000.0f,1.0f,0.001f,0.0f);

        s_imu_context.attitude_initialized = 1U;

    }


    /*
     * 沿用Keil工程的轴顺序：
     * X、Y、Z轴不额外交换，也不在这里改变符号。
     *
     * 陀螺仪使用已经减去启动零漂的数据。
     */
    IMU_QuaternionEKF_Update(s_imu_data.measurement.gyro_corrected_rad_s[0],
    s_imu_data.measurement.gyro_corrected_rad_s[1],
     s_imu_data.measurement.gyro_corrected_rad_s[2],

     s_imu_data.measurement.accel_m_s2[0],
     s_imu_data.measurement.accel_m_s2[1],
     s_imu_data.measurement.accel_m_s2[2]
 );

    /*
     * 只保存双轴云台实际需要的数据。
     */
    s_imu_data.attitude.pitch_deg=Get_Pitch();
    s_imu_data.attitude.yaw_deg=Get_Yaw();
    s_imu_data.attitude.yaw_total_deg=Get_YawTotalAngle();
    /*
 * 生成云台Pitch、Yaw速度反馈。
 *
 * 使用已经减去启动零漂的角速度，
 * 不允许使用gyro_raw_rad_s。
 */
    s_imu_data.attitude.pitch_rate_deg_s =
        IMU_GIMBAL_PITCH_GYRO_SIGN *
        s_imu_data.measurement
            .gyro_corrected_rad_s[IMU_GIMBAL_PITCH_GYRO_AXIS] *
        IMU_RAD_TO_DEG;

    s_imu_data.attitude.yaw_rate_deg_s =
        IMU_GIMBAL_YAW_GYRO_SIGN *
        s_imu_data.measurement
            .gyro_corrected_rad_s[IMU_GIMBAL_YAW_GYRO_AXIS] *
        IMU_RAD_TO_DEG;
}




/**
 * @brief 初始化IMU模块和BMI088
 */
uint8_t IMU_Init(void)
{
    /*
     * 每次初始化都从确定状态开始，
     * 避免复位或重新初始化后保留旧数据。
     */
    IMU_ResetState();

    /*
     * 初始化BMI088。
     *
     * 在调用IMU_Init()之前，
     * System_Init()必须已经执行DWT_Init()。
     */
    s_imu_data.status.init_result = BMI088_Init();
    /*
    * 初始化成功后等待温度达到30℃。
    * 初始化失败则直接进入错误状态。
    */
    if (s_imu_data.status.init_result ==0U)
    {
        s_imu_data.status.state =
            IMU_STATE_WAIT_TEMPERATURE;
    }
    else
    {
        s_imu_data.status.state =
            IMU_STATE_ERROR;
    }



    /*
     * BMI088初始化结束后再记录DWT时间基准，
     * 避免把传感器初始化耗时计入第一次采样周期。
     */
    s_imu_context.last_cycle_count = DWT->CYCCNT;
    s_imu_context.timing_ready = 0U;

    return s_imu_data.status.init_result;
}


/**
 * @brief 执行一次IMU数据更新
 */
void IMU_Update(void)
{
    /*
     * 初始化失败时不继续访问传感器。
     */
    if (s_imu_data.status.init_result != 0U)
    {
        return;
    }

    /*
     * 计算当前更新与上一次更新之间的真实时间。
     *
     * DWT_GetDeltaT()会同时更新last_cycle_count，
     * 返回值单位为秒。
     */
    const float current_dt_s =
        DWT_GetDeltaT(&s_imu_context.last_cycle_count);

    /*
     * 读取BMI088传感器数据。
     *
     * 当前仍然读取未经坐标映射和零漂补偿的数据。
     */
    BMI088_read(
        s_imu_data.measurement.gyro_raw_rad_s,
        s_imu_data.measurement.accel_m_s2,
        &s_imu_data.measurement.temperature_c
    );

    /*
    * 检查温度是否达到零漂校准启动条件。
    */
    IMU_UpdateTemperatureState();
    /*
    * 处理启动零漂校准，并生成修正后的角速度。
     */
    IMU_ProcessGyroscope();


    /*
     * 第一次更新不存在有效的上一帧时间，
     * 因此第一帧dt设置为0。
     */
    if (s_imu_context.timing_ready == 0U)
    {
        s_imu_context.timing_ready = 1U;
        s_imu_data.runtime.dt_s = 0.0f;
    }
    else
    {
        s_imu_data.runtime.dt_s = current_dt_s;
    }
    /*
    * 零漂校准完成后执行姿态解算。
    */
    IMU_UpdateAttitude();

    s_imu_data.runtime.sample_count++;
    s_imu_data.status.data_valid = 1U;
}


/**
 * @brief 获取IMU模块的只读数据
 */
const IMU_Data_t *IMU_GetData(void)
{
    return &s_imu_data;
}