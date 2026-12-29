/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : alg_PID.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

//
// Created by midori on 2025/8/25.
//

#ifndef C_BOARD_PID_H
#define C_BOARD_PID_H

#include "main.h"
#include "drv_math.h"

/**
 * @brief 微分先行
 *
 */
enum Enum_PID_D_First
{
    PID_D_First_DISABLE = 0,
    PID_D_First_ENABLE,
};

/**
 * @brief Reusable, PID算法
 *
 */
class Class_PID
{
private:

    // PID计时器周期, s
    float D_T = 0.0f;
    // 死区, Error在其绝对值内不输出
    float Dead_Zone = 0.0f;
    // 微分先行
    Enum_PID_D_First D_First = PID_D_First_DISABLE;

    // 常量

    // 内部变量

    // 之前的当前值
    float Pre_Now = 0.0f;
    // 之前的目标值
    float Pre_Target = 0.0f;
    // 之前的输出值
    float Pre_Out = 0.0f;
    // 前向误差
    float Pre_Error = 0.0f;

    // 目标值
    float Target = 0.0f;
    // 当前值
    float Now = 0.0f;
    // 输出值
    float Out = 0.0f;

    // 写变量

    // PID的P
    float K_P = 0.0f;
    // PID的I
    float K_I = 0.0f;
    // PID的D
    float K_D = 0.0f;
    // 前馈
    float K_F = 0.0f;

    // 积分限幅, 0为不限制
    float I_Out_Max = 0;
    // 输出限幅, 0为不限制
    float Out_Max = 0;

    // 变速积分定速内段阈值, 0为不限制
    float I_Variable_Speed_A = 0.0f;
    // 变速积分变速区间, 0为不限制
    float I_Variable_Speed_B = 0.0f;
    // 积分分离阈值，需为正数, 0为不限制
    float I_Separate_Threshold = 0.0f;

    // 积分值
    float Integral_Error = 0.0f;
public:
    void Init(float kp, float ki, float kd, float kf,
    float i_Out_Max, float out_Max, float d_T = 0.001f, float dead_Zone = 0.0f,
    float i_Variable_Speed_A = 0.0f, float i_Variable_Speed_B = 0.0f,
    float i_Separate_Threshold = 0.0f , Enum_PID_D_First d_First = PID_D_First_DISABLE);


    void Reset();


    inline float Get_Integral_Error() const;

    inline float Get_K_P() const;

    inline float Get_K_I() const;

    inline float Get_K_D() const;

    inline float Get_K_F() const;

    inline float Get_Out() const;

    // [Pitch串口观测 2026-10-25] 只读暴露PID当前目标/反馈；Target包含本次死区处理，Reset后两者为0，不改变控制计算。
    inline float Get_Target() const { return Target; }
    inline float Get_Now() const { return Now; }

    inline void Set_K_P(float kp);

    inline void Set_K_I(float ki);

    inline void Set_K_D(float kd);

    inline void Set_K_F(float kf);

    inline void Set_I_Out_Max(float i_Out_Max);

    inline void Set_Out_Max(float out_Max);

    inline void Set_I_Variable_Speed_A(float i_variable_Speed_I_A);

    inline void Set_I_Variable_Speed_B(float i_variable_Speed_I_B);

    inline void Set_I_Separate_Threshold(float i_Separate_Threshold);

    inline void Set_Target(float target);

    inline void Set_Now(float now);

    inline void Set_Integral_Error(float integral_Error);

    void TIM_Calculate_PeriodElapsedCallback();
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
inline float Class_PID::Get_Integral_Error() const
{
    return (Integral_Error);
}

/**
 * @brief 获取输出值
 *
 * @return float 输出值
 */
inline float Class_PID::Get_Out() const
{
    return (Out);
}

/**
 * @brief 设定PID的P
 *
 * @param kp
 */
inline void Class_PID::Set_K_P(float kp)
{
    K_P = kp;
}

/**
 * @brief 设定PID的I
 *
 * @param ki
 */
inline void Class_PID::Set_K_I(float ki)
{
    K_I = ki;
}

/**
 * @brief 设定PID的D
 *
 * @param kd
 */
inline void Class_PID::Set_K_D(float kd)
{
    K_D = kd;
}

/**
 * @brief 设定前馈
 *
 * @param kf
 */
inline void Class_PID::Set_K_F(float kf)
{
    K_F = kf;
}

/**
 * @brief 设定积分限幅, 0为不限制
 *
 * @param i_Out_Max
 */
inline void Class_PID::Set_I_Out_Max(float i_Out_Max)
{
    I_Out_Max = i_Out_Max;
}

/**
 * @brief 设定输出限幅, 0为不限制
 *
 * @param out_Max
 */
inline void Class_PID::Set_Out_Max(float out_Max)
{
    Out_Max = out_Max;
}

/**
 * @brief 设定定速内段阈值, 0为不限制
 *
 * @param i_variable_Speed_I_A
 */
inline void Class_PID::Set_I_Variable_Speed_A(float i_variable_Speed_I_A)
{
    I_Variable_Speed_A = i_variable_Speed_I_A;
}

/**
 * @brief 设定变速区间, 0为不限制
 *
 * @param i_variable_Speed_I_B
 */
inline void Class_PID::Set_I_Variable_Speed_B(float i_variable_Speed_I_B)
{
    I_Variable_Speed_B = i_variable_Speed_I_B;
}

/**
 * @brief 设定积分分离阈值，需为正数, 0为不限制
 *
 * @param i_Separate_Threshold
 */
inline void Class_PID::Set_I_Separate_Threshold(float i_Separate_Threshold)
{
    I_Separate_Threshold = i_Separate_Threshold;
}

/**
 * @brief 设定目标值
 *
 * @param target
 */
inline void Class_PID::Set_Target(float target)
{
    Target = target;
}

/**
 * @brief 设定当前值
 *
 * @param now
 */
inline void Class_PID::Set_Now(float now)
{
    Now = now;
}

/**
 * @brief 设定积分, 一般用于积分清零
 *
 * @param integral_Error
 */
inline void Class_PID::Set_Integral_Error(float integral_Error)
{
    Integral_Error = integral_Error;
}

inline float Class_PID::Get_K_P() const {
    return ( K_P );
}

inline float Class_PID::Get_K_I() const {
    return ( K_I );
}

inline float Class_PID::Get_K_D() const {
    return ( K_D );
}





#endif //C_BOARD_PID_H
