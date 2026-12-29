/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : alg_filter.cpp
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
* @file alg_filter.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 滤波器
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-09-25 1.1 可自定义滤波器阶数
 *
 * @copyright Copyright (c) 2023
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter.h"
#include <cmath>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/


/**
 * @brief 初始化一阶低通滤波器。
 *
 * @param __Coefficient 滤波系数, 越小滤波越强。
 * @param __Now 初始值。
 */
void Class_Filter_LowPass::Init(float __Coefficient, float __Now)
{
    Coefficient = __Coefficient;
    Math_Constrain(&Coefficient, 0.0f, 1.0f);
    Now = __Now;
    Out = __Now;
}

/**
 * @brief 执行一阶低通滤波计算。
 * @note  对应旧工程常用形式: y(k)=y(k-1)+a*(x(k)-y(k-1))。
 */
void Class_Filter_LowPass::TIM_Calculate_PeriodElapsedCallback()
{
    Out = Out + Coefficient * (Now - Out);
}

/**
 * @brief 初始化Kalman滤波器
 *
 * @param __Error_Measure 测量误差
 * @param __Now 当前值
 * @param __Error_Estimate 估计误差
 * @param __Process_Noise 过程噪声 (关键优化新增)
 */
void Class_Filter_Kalman::Init(float __Error_Measure, float __Now, float __Error_Estimate, float __Process_Noise)
{
    Error_Measure = __Error_Measure;
    Now = __Now;
    Error_Estimate = __Error_Estimate;
    Process_Noise = __Process_Noise;
    Out = __Now;
}

/**
 * @brief 滤波器调整值, 周期与采样周期相同
 *
 */
void Class_Filter_Kalman::TIM_Calculate_PeriodElapsedCallback()
{
    // [CN] 预测更新：引入过程噪声 Q，确保系统动态响应能力
    Error_Estimate += Process_Noise;

    Kalman_Gain = Error_Estimate / (Error_Estimate + Error_Measure);

    Out = Out + Kalman_Gain * (Now - Out);

    Error_Estimate = (1.0f - Kalman_Gain) * Error_Estimate;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
/* -------------------------------------------------------------------------- */
/* 6轴 MEKF 姿态卡尔曼滤波器                                                   */
/* -------------------------------------------------------------------------- */

namespace
{
    constexpr float kFilterPi = 3.14159265358979323846f;
    constexpr float kFilterTwoPi = 6.28318530717958647692f;

    inline float Filter_Wrap_Rad(float rad)
    {
        while (rad > kFilterPi) { rad -= kFilterTwoPi; }
        while (rad < -kFilterPi) { rad += kFilterTwoPi; }
        return rad;
    }

    inline float Filter_Norm3(const float v[3])
    {
        return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    }
}

void Class_Filter_MEKF_6Axis::Init(float __Sample_Time,
                                   float __Accel_Noise,
                                   float __Gyro_Noise,
                                   float __Gyro_Bias_Noise,
                                   float __Accel_Correct_Tol_G)
{
    Dt = (__Sample_Time > 1.0e-6f) ? __Sample_Time : 0.002f;
    Accel_Noise = (__Accel_Noise > 1.0e-9f) ? __Accel_Noise : 0.02f;
    Gyro_Noise = (__Gyro_Noise > 1.0e-12f) ? __Gyro_Noise : 1.0e-5f;
    Gyro_Bias_Noise = (__Gyro_Bias_Noise > 1.0e-12f) ? __Gyro_Bias_Noise : 1.0e-7f;
    Accel_Correct_Tol_G = (__Accel_Correct_Tol_G > 1.0e-6f) ? __Accel_Correct_Tol_G : 0.45f;
    Reset();
    Initialized = true;
}

void Class_Filter_MEKF_6Axis::Reset()
{
    Q[0] = 1.0f; Q[1] = 0.0f; Q[2] = 0.0f; Q[3] = 0.0f;

    for (uint8_t i = 0U; i < 3U; ++i)
    {
        Bias_Gyro[i] = 0.0f;
        Last_Corrected_Gyro[i] = 0.0f;
    }
    for (uint8_t i = 0U; i < 6U; ++i)
    {
        for (uint8_t j = 0U; j < 6U; ++j)
        {
            P[i][j] = 0.0f;
        }
    }
    P[0][0] = 0.01f; P[1][1] = 0.01f; P[2][2] = 0.01f;
    P[3][3] = 1.0e-5f; P[4][4] = 1.0e-5f; P[5][5] = 1.0e-5f;

    Roll_Rad = 0.0f;
    Pitch_Rad = 0.0f;
    Yaw_Rad = 0.0f;
    Yaw_Total_Rad = 0.0f;
    Last_Yaw_Rad = 0.0f;
    Attitude_Initialized = false;
    Yaw_Total_Initialized = false;
    Ready = false;
}

void Class_Filter_MEKF_6Axis::Set_Sample_Time(float __Sample_Time)
{
    if (__Sample_Time > 1.0e-6f)
    {
        Dt = __Sample_Time;
    }
}

bool Class_Filter_MEKF_6Axis::Update(const float __Accel_G[3],
                                     const float __Gyro_Radps[3],
                                     bool __Allow_Static_Init,
                                     bool __Allow_Accel_Correct)
{
    if (!Initialized)
    {
        Init();
    }

    if (!Attitude_Initialized)
    {
        Ready = false;
        if (!__Allow_Static_Init)
        {
            return false;
        }
        Initialize_Attitude_From_Accel(__Accel_G);
        if (!Attitude_Initialized)
        {
            return false;
        }
        Ready = true;
    }

    Predict(__Gyro_Radps);
    /* 仿 easytan-Sentry：动态时仅预测，只有静止/近似静止才用加速度修正 roll/pitch。 */
    if (__Allow_Accel_Correct)
    {
        Correct(__Accel_G);
    }

    GetEuler(Roll_Rad, Pitch_Rad, Yaw_Rad);
    Yaw_Rad = Filter_Wrap_Rad(Yaw_Rad);

    if (!Yaw_Total_Initialized)
    {
        Last_Yaw_Rad = Yaw_Rad;
        Yaw_Total_Rad = Yaw_Rad;
        Yaw_Total_Initialized = true;
    }
    else
    {
        const float yaw_delta = Filter_Wrap_Rad(Yaw_Rad - Last_Yaw_Rad);
        Yaw_Total_Rad += yaw_delta;
        Last_Yaw_Rad = Yaw_Rad;
    }

    Ready = true;
    return true;
}

void Class_Filter_MEKF_6Axis::Predict(const float gyro[3])
{
    const float wx = gyro[0] - Bias_Gyro[0];
    const float wy = gyro[1] - Bias_Gyro[1];
    const float wz = gyro[2] - Bias_Gyro[2];
    Last_Corrected_Gyro[0] = wx;
    Last_Corrected_Gyro[1] = wy;
    Last_Corrected_Gyro[2] = wz;

    const float omega_norm = sqrtf(wx * wx + wy * wy + wz * wz);
    float dq[4];
    if (omega_norm > 1.0e-7f)
    {
        const float half_theta = 0.5f * omega_norm * Dt;
        const float scale = sinf(half_theta) / omega_norm;
        dq[0] = cosf(half_theta);
        dq[1] = wx * scale;
        dq[2] = wy * scale;
        dq[3] = wz * scale;
    }
    else
    {
        dq[0] = 1.0f;
        dq[1] = 0.5f * wx * Dt;
        dq[2] = 0.5f * wy * Dt;
        dq[3] = 0.5f * wz * Dt;
    }

    float q_new[4] = {0.0f};
    QuatMultiply(Q, dq, q_new);
    Q[0] = q_new[0]; Q[1] = q_new[1]; Q[2] = q_new[2]; Q[3] = q_new[3];
    QuatNormalize(Q);

    float P_pred[6][6] = {{0.0f}};
    const float dt = Dt;
    const float q_theta = Gyro_Noise * dt * dt;
    const float q_beta = Gyro_Bias_Noise * dt;
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        for (uint8_t j = 0U; j < 3U; ++j)
        {
            P_pred[i][j] = P[i][j]
                          - dt * P[i][j + 3U]
                          - dt * P[i + 3U][j]
                          + dt * dt * P[i + 3U][j + 3U];
            P_pred[i][j + 3U] = P[i][j + 3U] - dt * P[i + 3U][j + 3U];
            P_pred[i + 3U][j] = P[i + 3U][j] - dt * P[i + 3U][j + 3U];
            P_pred[i + 3U][j + 3U] = P[i + 3U][j + 3U];
        }
    }
    P_pred[0][0] += q_theta; P_pred[1][1] += q_theta; P_pred[2][2] += q_theta;
    P_pred[3][3] += q_beta;  P_pred[4][4] += q_beta;  P_pred[5][5] += q_beta;
    for (uint8_t i = 0U; i < 6U; ++i)
    {
        for (uint8_t j = 0U; j < 6U; ++j)
        {
            P[i][j] = P_pred[i][j];
        }
    }
}

void Class_Filter_MEKF_6Axis::Correct(const float accel[3])
{
    const float accel_norm = Filter_Norm3(accel);
    if (accel_norm < 1.0e-6f) return;
    if (fabsf(accel_norm - 1.0f) > Accel_Correct_Tol_G) return;

    const float ax = accel[0] / accel_norm;
    const float ay = accel[1] / accel_norm;
    const float az = accel[2] / accel_norm;
    const float obs_roll = atan2f(ay, az);
    const float obs_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    float pred_roll = 0.0f, pred_pitch = 0.0f, pred_yaw = 0.0f;
    GetEuler(pred_roll, pred_pitch, pred_yaw);
    const float err_roll = Filter_Wrap_Rad(obs_roll - pred_roll);
    const float err_pitch = Filter_Wrap_Rad(obs_pitch - pred_pitch);

    const float r_measure = (Accel_Noise > 1.0e-9f) ? Accel_Noise : 0.02f;
    const float s_roll = P[0][0] + r_measure;
    const float s_pitch = P[1][1] + r_measure;
    if (fabsf(s_roll) < 1.0e-9f || fabsf(s_pitch) < 1.0e-9f) return;

    const float k_roll_theta = P[0][0] / s_roll;
    const float k_pitch_theta = P[1][1] / s_pitch;
    const float k_roll_beta = P[3][0] / s_roll;
    const float k_pitch_beta = P[4][1] / s_pitch;

    const float delta_theta_roll = k_roll_theta * err_roll;
    const float delta_theta_pitch = k_pitch_theta * err_pitch;
    Bias_Gyro[0] += k_roll_beta * err_roll;
    Bias_Gyro[1] += k_pitch_beta * err_pitch;

    const float dq[4] = {1.0f, 0.5f * delta_theta_roll, 0.5f * delta_theta_pitch, 0.0f};
    float q_new[4] = {0.0f};
    QuatMultiply(Q, dq, q_new);
    Q[0] = q_new[0]; Q[1] = q_new[1]; Q[2] = q_new[2]; Q[3] = q_new[3];
    QuatNormalize(Q);

    const float one_minus_k_roll = 1.0f - k_roll_theta;
    const float one_minus_k_pitch = 1.0f - k_pitch_theta;
    for (uint8_t j = 0U; j < 6U; ++j)
    {
        P[0][j] *= one_minus_k_roll;
        P[1][j] *= one_minus_k_pitch;
    }
    for (uint8_t i = 0U; i < 6U; ++i)
    {
        P[i][0] *= one_minus_k_roll;
        P[i][1] *= one_minus_k_pitch;
    }
    if (P[0][0] < 1.0e-8f) P[0][0] = 1.0e-8f;
    if (P[1][1] < 1.0e-8f) P[1][1] = 1.0e-8f;
    if (P[3][3] < 1.0e-10f) P[3][3] = 1.0e-10f;
    if (P[4][4] < 1.0e-10f) P[4][4] = 1.0e-10f;
    for (uint8_t i = 0U; i < 6U; ++i)
    {
        for (uint8_t j = i + 1U; j < 6U; ++j)
        {
            const float sym = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = sym;
            P[j][i] = sym;
        }
    }
}

void Class_Filter_MEKF_6Axis::Initialize_Attitude_From_Accel(const float accel[3])
{
    const float norm = Filter_Norm3(accel);
    if (norm < 1.0e-6f)
    {
        Attitude_Initialized = false;
        Ready = false;
        return;
    }
    const float ax = accel[0] / norm;
    const float ay = accel[1] / norm;
    const float az = accel[2] / norm;
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float yaw = 0.0f;
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);
    const float cy = cosf(yaw * 0.5f);
    const float sy = sinf(yaw * 0.5f);
    Q[0] = cr * cp * cy + sr * sp * sy;
    Q[1] = sr * cp * cy - cr * sp * sy;
    Q[2] = cr * sp * cy + sr * cp * sy;
    Q[3] = cr * cp * sy - sr * sp * cy;
    QuatNormalize(Q);
    Roll_Rad = roll;
    Pitch_Rad = pitch;
    Yaw_Rad = yaw;
    Last_Yaw_Rad = yaw;
    Yaw_Total_Rad = yaw;
    Attitude_Initialized = true;
    Yaw_Total_Initialized = true;
    Ready = true;
}

void Class_Filter_MEKF_6Axis::GetEuler(float &roll, float &pitch, float &yaw) const
{
    const float q0 = Q[0];
    const float q1 = Q[1];
    const float q2 = Q[2];
    const float q3 = Q[3];
    roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                  1.0f - 2.0f * (q1 * q1 + q2 * q2));
    const float sinp = 2.0f * (q0 * q2 - q3 * q1);
    pitch = (fabsf(sinp) >= 1.0f) ? copysignf(kFilterPi * 0.5f, sinp) : asinf(sinp);
    yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                 1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

void Class_Filter_MEKF_6Axis::QuatMultiply(const float q1[4], const float q2[4], float q_out[4]) const
{
    q_out[0] = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    q_out[1] = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    q_out[2] = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    q_out[3] = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
}

void Class_Filter_MEKF_6Axis::QuatNormalize(float q[4]) const
{
    const float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (norm < 1.0e-9f)
    {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
        return;
    }
    const float inv_norm = 1.0f / norm;
    q[0] *= inv_norm;
    q[1] *= inv_norm;
    q[2] *= inv_norm;
    q[3] *= inv_norm;
}
