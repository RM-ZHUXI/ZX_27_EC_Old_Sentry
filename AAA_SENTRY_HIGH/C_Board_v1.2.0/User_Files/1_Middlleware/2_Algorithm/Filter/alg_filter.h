/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : alg_filter.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

/**
 * @file alg_filter.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 滤波器
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-09-25 1.1 可自定义滤波器阶数
 *
 * @copyright Copyright (c) 2023
 *
 */

#ifndef ALG_FILTER_H
#define ALG_FILTER_H

/* Includes ------------------------------------------------------------------*/

#include "drv_math.h"

/* Exported macros -----------------------------------------------------------*/

// 采样频率
#define FOURIER_FILTER_DEFAULT_SAMPLING_FREQUENCY (1000.0f)

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 滤波器类型
 *
 */
enum Enum_Filter_Fourier_Type
{
    Filter_Fourier_Type_LOWPASS = 0,
    Filter_Fourier_Type_HIGHPASS,
    Filter_Fourier_Type_BANDPASS,
    Filter_Fourier_Type_BANDSTOP,
};

/**
 * @brief Reusable, Fourier滤波器算法
 *
 */
template<uint32_t Filter_Fourier_Order = 50>
class Class_Filter_Fourier
{
public:
    void Init(float __Value_Constrain_Low = 0.0f, float __Value_Constrain_High = 1.0f,
        Enum_Filter_Fourier_Type __Filter_Fourier_Type = Filter_Fourier_Type_LOWPASS,
        float __Frequency_Low = 0.0f, float __Frequency_High = FOURIER_FILTER_DEFAULT_SAMPLING_FREQUENCY / 2.0f,
        float __Sampling_Frequency = FOURIER_FILTER_DEFAULT_SAMPLING_FREQUENCY);

    inline float Get_Out();

    inline void Set_Now(float __Now);

    void TIM_Calculate_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 输入限幅
    float Value_Constrain_Low;
    float Value_Constrain_High;

    // 滤波器类型
    Enum_Filter_Fourier_Type Filter_Fourier_Type;
    // 滤波器特征低频
    float Frequency_Low;
    // 滤波器特征高频
    float Frequency_High;
    // 滤波器采样频率
    float Sampling_Frequency;

    // 常量

    // 内部变量

    // 卷积系统函数向量
    float System_Function[Filter_Fourier_Order + 1];

    // 输入信号向量
    float Input_Signal[Filter_Fourier_Order + 1];

    // 新数据指示向量
    uint32_t Signal_Flag = 0;

    // 读变量

    // 输出值
    float Out = 0;

    // 写变量

    // 内部函数
};


/**
 * @brief Reusable, 一阶低通滤波器算法
 * @note  该类用于迁移旧工程中常用的一阶低通滤波处理，保留“上一拍输出 + 本拍输入”
 *        的简单实时风格，适合电机速度、角速度等反馈量的在线平滑。
 */
class Class_Filter_LowPass
{
public:
    void Init(float __Coefficient = 0.2f, float __Now = 0.0f);

    inline float Get_Out() const;

    inline void Set_Now(float __Now);

    void TIM_Calculate_PeriodElapsedCallback();

protected:
    // 滤波系数, 范围建议 0.0~1.0, 系数越小越平滑
    float Coefficient = 0.2f;
    // 当前输入值
    float Now = 0.0f;
    // 当前输出值
    float Out = 0.0f;
};

/**
 * @brief Reusable, Kalman滤波器算法
 *
 */
class Class_Filter_Kalman
{
public:
    // [CN] 增加了过程噪声 __Process_Noise 参数
    void Init(float __Error_Measure = 1.0f, float __Now = 0.0f, float __Error_Estimate = 1.0f, float __Process_Noise = 0.001f);

    inline float Get_Out();

    inline void Set_Now(float __Now);

    void TIM_Calculate_PeriodElapsedCallback();

protected:
    // 初始化相关常量

    // 测量误差
    float Error_Measure;

    // 常量

    // 内部变量

    // 估计误差
    float Error_Estimate = 1.0f;
    // 过程噪声 (防止滤波器卡死)
    float Process_Noise = 0.001f;
    // 增益
    float Kalman_Gain = 0.0f;

    // 读变量

    // 输出值
    float Out = 0.0f;

    // 写变量

    // 当前值
    float Now = 0.0f;

    // 内部函数
};


/**
 * @brief Reusable, 6轴 MEKF 姿态卡尔曼滤波器
 * @note  仅依赖加速度计 + 陀螺仪。输入单位：accel=g，gyro=rad/s；输出欧拉角为 rad。
 *        具体 IMU 驱动、静止判定、控制零点映射不放在这里。
 */
class Class_Filter_MEKF_6Axis
{
public:
    void Init(float __Sample_Time = 0.002f,
              float __Accel_Noise = 0.020f,
              float __Gyro_Noise = 1.0e-5f,
              float __Gyro_Bias_Noise = 1.0e-7f,
              float __Accel_Correct_Tol_G = 0.45f);

    void Reset();
    void Set_Sample_Time(float __Sample_Time);

    /**
     * @brief 更新 MEKF。
     * @param __Accel_G 加速度，单位 g
     * @param __Gyro_Radps 陀螺仪角速度，单位 rad/s
     * @param __Allow_Static_Init 是否允许在当前帧用加速度初始化姿态
     * @return true=滤波器已 ready，可作为闭环反馈
     */
    bool Update(const float __Accel_G[3],
                const float __Gyro_Radps[3],
                bool __Allow_Static_Init,
                bool __Allow_Accel_Correct = true);

    inline bool Is_Ready() const { return Ready; }
    // [手眼标定USB 2026-10-06] 只读复制融合原始wxyz，不叠加云台机械零位或控制映射。
    inline void Copy_Quaternion(float out[4]) const
    {
        for (uint8_t i = 0U; i < 4U; ++i) out[i] = Q[i];
    }
    inline float Get_Roll_Rad() const { return Roll_Rad; }
    inline float Get_Pitch_Rad() const { return Pitch_Rad; }
    inline float Get_Yaw_Rad() const { return Yaw_Rad; }
    inline float Get_Yaw_Total_Rad() const { return Yaw_Total_Rad; }
    inline float Get_Gyro_Bias_X_Radps() const { return Bias_Gyro[0]; }
    inline float Get_Gyro_Bias_Y_Radps() const { return Bias_Gyro[1]; }
    inline float Get_Gyro_Bias_Z_Radps() const { return Bias_Gyro[2]; }
    inline float Get_Corrected_Gyro_X_Radps() const { return Last_Corrected_Gyro[0]; }
    inline float Get_Corrected_Gyro_Y_Radps() const { return Last_Corrected_Gyro[1]; }
    inline float Get_Corrected_Gyro_Z_Radps() const { return Last_Corrected_Gyro[2]; }

private:
    void Predict(const float gyro[3]);
    void Correct(const float accel[3]);
    void Initialize_Attitude_From_Accel(const float accel[3]);
    void GetEuler(float &roll, float &pitch, float &yaw) const;
    void QuatMultiply(const float q1[4], const float q2[4], float q_out[4]) const;
    void QuatNormalize(float q[4]) const;

    float Q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float Bias_Gyro[3] = {0.0f, 0.0f, 0.0f};
    float P[6][6] = {{0.0f}};
    float Dt = 0.002f;
    float Accel_Noise = 0.02f;
    float Gyro_Noise = 1.0e-5f;
    float Gyro_Bias_Noise = 1.0e-7f;
    float Accel_Correct_Tol_G = 0.45f;

    float Roll_Rad = 0.0f;
    float Pitch_Rad = 0.0f;
    float Yaw_Rad = 0.0f;
    float Yaw_Total_Rad = 0.0f;
    float Last_Yaw_Rad = 0.0f;
    float Last_Corrected_Gyro[3] = {0.0f, 0.0f, 0.0f};

    bool Initialized = false;
    bool Attitude_Initialized = false;
    bool Yaw_Total_Initialized = false;
    bool Ready = false;
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 初始化滤波器
 *
 * @tparam Filter_Fourier_Order 滤波器阶数
 * @param __Value_Constrain_Low 滤波器最小值, 全0不限制
 * @param __Value_Constrain_High 滤波器最大值, 全0不限制
 * @param __Filter_Fourier_Type 滤波器类型
 * @param __Frequency_Low 滤波器特征低频, 非高通有效
 * @param __Frequency_High 滤波器特征高频, 非低通有效
 * @param __Sampling_Frequency 滤波器采样频率
 */
template<uint32_t Filter_Fourier_Order>
void Class_Filter_Fourier<Filter_Fourier_Order>::Init(float __Value_Constrain_Low, float __Value_Constrain_High, Enum_Filter_Fourier_Type __Filter_Fourier_Type, float __Frequency_Low, float __Frequency_High, float __Sampling_Frequency)
{
    Value_Constrain_Low = __Value_Constrain_Low;
    Value_Constrain_High = __Value_Constrain_High;
    Filter_Fourier_Type = __Filter_Fourier_Type;
    Frequency_Low = __Frequency_Low;
    Frequency_High = __Frequency_High;
    Sampling_Frequency = __Sampling_Frequency;

    // 将所有计算所得值进行softmax操作成和为1的值
    float system_function_sum = 0.0f;
    // 特征低角速度
    float omega_low;
    // 特征高角速度
    float omega_high;

    omega_low = 2.0f * PI * Frequency_Low / Sampling_Frequency;
    omega_high = 2.0f * PI * Frequency_High / Sampling_Frequency;

    // 计算滤波器系统

    switch (Filter_Fourier_Type)
    {
    case (Filter_Fourier_Type_LOWPASS):
    {
        for (int i = 0; i < Filter_Fourier_Order + 1; i++)
        {
            System_Function[i] = omega_low / PI * Math_Sinc((i - Filter_Fourier_Order / 2.0f) * omega_low / PI);
        }

        break;
    }
    case (Filter_Fourier_Type_HIGHPASS):
    {
        for (int i = 0; i < Filter_Fourier_Order + 1; i++)
        {
            System_Function[i] = Math_Sinc(i - Filter_Fourier_Order / 2.0f) - omega_high / PI * Math_Sinc((i - Filter_Fourier_Order / 2.0f) * omega_high / PI);
        }

        break;
    }
    case (Filter_Fourier_Type_BANDPASS):
    {
        for (int i = 0; i < Filter_Fourier_Order + 1; i++)
        {
            System_Function[i] = omega_high / PI * Math_Sinc((i - Filter_Fourier_Order / 2.0f) * omega_high / PI) - omega_low / PI * Math_Sinc((i - Filter_Fourier_Order / 2.0f) * omega_low / PI);
        }

        break;
    }
    case (Filter_Fourier_Type_BANDSTOP):
    {
        for (int i = 0; i < Filter_Fourier_Order + 1; i++)
        {
            System_Function[i] = Math_Sinc(i - Filter_Fourier_Order / 2.0f) + omega_low / PI * Math_Sinc((i - Filter_Fourier_Order / 2.0f) * omega_low / PI) - omega_high / PI * Math_Sinc((i - Filter_Fourier_Order / 2.0f) * omega_high / PI);
        }

        break;
    }
    }

    for (int i = 0; i < Filter_Fourier_Order + 1; i++)
    {
        system_function_sum += System_Function[i];
    }

    for (int i = 0; i < Filter_Fourier_Order + 1; i++)
    {
        System_Function[i] /= system_function_sum;
    }
}

/**
 * @brief 滤波器调整值, 周期与采样周期相同
 *
 * @tparam Filter_Fourier_Order 滤波器阶数
 */
template<uint32_t Filter_Fourier_Order>
void Class_Filter_Fourier<Filter_Fourier_Order>::TIM_Calculate_PeriodElapsedCallback()
{
    Out = 0.0f;
    uint32_t current_idx = Signal_Flag;

    // 执行卷积操作
    for (int i = 0; i < Filter_Fourier_Order + 1; i++)
    {
        // [CN] 优化：手动维护索引，避免昂贵的取模运算 %
        Out += System_Function[i] * Input_Signal[current_idx];
        if (++current_idx > Filter_Fourier_Order) current_idx = 0;
    }
}

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
template<uint32_t Filter_Fourier_Order>
inline float Class_Filter_Fourier<Filter_Fourier_Order>::Get_Out()
{
    return (Out);
}

/**
 * @brief 设定当前值
 *
 * @param __Now 当前值
 */
template<uint32_t Filter_Fourier_Order>
inline void Class_Filter_Fourier<Filter_Fourier_Order>::Set_Now(float __Now)
{
    // 输入限幅, 全0为不限制
    if (Value_Constrain_Low != 0.0f || Value_Constrain_High != 0.0f)
    {
        Math_Constrain(&__Now, Value_Constrain_Low, Value_Constrain_High);
    }

    // 将当前值放入被卷积的信号中
    Input_Signal[Signal_Flag] = __Now;

    // [CN] 索引轮回处理
    if (++Signal_Flag > Filter_Fourier_Order)
    {
        Signal_Flag = 0;
    }
}

/**
 * @brief 获取低通滤波输出值
 *
 * @return float 输出值
 */
inline float Class_Filter_LowPass::Get_Out()  const
{
    return (Out);
}

/**
 * @brief 设定一阶低通滤波当前输入值
 *
 * @param __Now 当前值
 */
inline void Class_Filter_LowPass::Set_Now(float __Now)
{
    Now = __Now;
}

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
inline float Class_Filter_Kalman::Get_Out()
{
    return (Out);
}

/**
 * @brief 设定当前值
 *
 * @param __Now 当前值
 */
inline void Class_Filter_Kalman::Set_Now(float __Now)
{
    Now = __Now;
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
