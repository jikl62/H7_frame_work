#ifndef H7_FRAMEWORK_FLY_ROBOT_IMU_TASK_H
#define H7_FRAMEWORK_FLY_ROBOT_IMU_TASK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief IMU传感器测量值
     *
     * 所有字段名称显式标明单位，避免后续误用。
     */
    typedef struct
    {
        /**
         * @brief BMI088直接读取的三轴角速度，单位：rad/s
        *
        * 该数据未经零漂修正。
        */
        float gyro_raw_rad_s[3];
        /**
        * @brief 减去启动零漂后的三轴角速度，单位：rad/s
        *
        * 后续云台速度反馈和姿态解算使用该数据。
        */
        float gyro_corrected_rad_s[3];


        /**
         * 加速度，单位：m/s^2
         *
         * 当前仍然是BMI088传感器坐标系，
         * 尚未执行零偏和尺度修正。
         */
        float accel_m_s2[3];

        /**
         * BMI088内部温度，单位：℃
         */
        float temperature_c;

    } IMU_Measurement_t;


    /**
     * @brief IMU更新运行信息
     *
     * 这些信息会参与后续姿态融合或用于判断数据是否更新，
     * 不是单纯为了调试而增加。
     */
    typedef struct
    {
        /**
         * 相邻两次IMU采样之间的真实时间，单位：秒
         */
        float dt_s;

        /**
         * 成功完成的数据更新次数
         *
         * 后续可作为数据序号，判断是否获得了新数据。
         */
        uint32_t sample_count;

    } IMU_RuntimeInfo_t;

    /**
     * @brief 陀螺仪零漂校准结果
    */
    typedef struct
    {
     /**
     * 三轴陀螺仪零偏，单位：rad/s
     */
     float gyro_bias_rad_s[3];

        /**
         * 当前已经连续采集的静止样本数
         *
         * 达到1000后，校准完成。
         */
        uint16_t sample_count;


    }IMU_GyroCalibration_t;

    /**
 * @brief 双轴云台需要的姿态结果
 *
 * 单位均为度。
 */
    typedef struct
    {
        /**
        * 炮口俯仰角。
 */
        float pitch_deg;

        /**
         * 当前偏航角，通常位于-180°到180°附近。
         */
        float yaw_deg;
        /**
        * 连续偏航角，可跨越正负180°边界连续累加。
 */
        float yaw_total_deg;

        /**
         * @brief 炮口Pitch轴角速度，单位：°/s
        *
        * 供后续Pitch速度环使用。
        */
        float pitch_rate_deg_s;

        /**
        * @brief 炮口Yaw轴角速度，单位：°/s
         *
         * 供后续Yaw速度环使用。
        */
        float yaw_rate_deg_s;

    }IMU_Attitude_t;

    /**
     * @brief IMU运行阶段
     *
     * 该状态机只管理云台IMU的启动过程：
     * 初始化、等待温度、零漂校准和正常姿态解算。
     */

typedef enum
{
    IMU_STATE_UNINITIALIZED=0,

    /**
     * BMI088初始化成功，但温度还没有达到30℃。
     */
    IMU_STATE_WAIT_TEMPERATURE,

    /**
     * 温度达到要求，下一阶段开始计算陀螺仪零漂。
     *
     * 本轮只会进入此状态，校准功能下一步再实现。
     */
    IMU_STATE_GYRO_CALIBRATION,

    /**
     * 零漂完成，允许执行姿态解算。
     */
    IMU_STATE_RUNNING,

    /**
     * BMI088初始化或运行异常。
     */
    IMU_STATE_ERROR


}IMU_State_e;


    /**
     * @brief IMU模块状态
     */

    typedef struct
    {
        /**
         * BMI088_Init()初始化结果：
         *
         * 0xFF：尚未初始化
         * 0：初始化成功
         * 1：加速度计初始化异常
         * 2：陀螺仪初始化异常
         */
        uint8_t init_result;

        /**
         * 是否至少成功读取过一次有效数据
         */
        uint8_t data_valid;

        /**
         * 当前IMU运行阶段。
        */
        IMU_State_e state;






    } IMU_Status_t;








    /**
     * @brief IMU模块对外数据快照
     */
    typedef struct
    {
        IMU_Measurement_t measurement;
        IMU_RuntimeInfo_t runtime;
        IMU_GyroCalibration_t calibration;
        IMU_Attitude_t attitude;
        IMU_Status_t status;

    } IMU_Data_t;


    /**
     * @brief 初始化IMU模块和BMI088硬件
     *
     * 调用本函数之前，DWT必须已经初始化。
     *
     * @return BMI088初始化结果
     */
    uint8_t IMU_Init(void);


    /**
     * @brief 执行一次IMU数据更新
     *
     * 当前阶段只执行：
     * 1. 计算真实采样间隔；
     * 2. 读取BMI088原始物理量；
     * 3. 更新数据状态。
     *
     * 后续零漂校准、坐标变换和姿态融合会逐步加入此流程。
     */
    void IMU_Update(void);


    /**
     * @brief 获取IMU数据的只读指针
     *
     * @return 指向IMU模块内部数据的只读指针
     */
    const IMU_Data_t *IMU_GetData(void);


#ifdef __cplusplus
}
#endif

#endif /* H7_FRAMEWORK_FLY_ROBOT_IMU_TASK_H */