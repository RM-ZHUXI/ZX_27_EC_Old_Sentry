/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : alg_PID.cpp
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

#include "alg_PID.h"

/**
 * @brief PID初始化
 *
 * @param kp P值
 * @param ki I值
 * @param kd D值
 * @param kf 前馈
 * @param i_Out_Max 积分限幅
 * @param out_Max 输出限幅
 * @param d_T 时间片长度
 * @param dead_Zone 死区误差阈值
 * @param i_Variable_Speed_A 变速积分误差阈值A
 * @param i_Variable_Speed_B 变速积分误差阈值B
 * @param i_Separate_Threshold 积分分离误差阈值
 * @param d_First 是否开启微分先行
 */
void Class_PID::Init(const float kp, const float ki, const float kd, const float kf,
    const float i_Out_Max, const float out_Max, const float d_T, const float dead_Zone,
    const float i_Variable_Speed_A, const float i_Variable_Speed_B,
    const float i_Separate_Threshold, const Enum_PID_D_First d_First)
{
    K_P = kp;
    K_I = ki;
    K_D = kd;
    K_F = kf;
    I_Out_Max = i_Out_Max;
    Out_Max = out_Max;
    D_T = d_T;
    Dead_Zone = dead_Zone;
    I_Variable_Speed_A = i_Variable_Speed_A;
    I_Variable_Speed_B = i_Variable_Speed_B;
    I_Separate_Threshold = i_Separate_Threshold;
    D_First = d_First;
}

/**
 * @brief PID复位，清除所有中间变量和历史记忆
 *
 * @note 建议在电机掉线、切换模式或系统初始化时调用，
 *       防止微分项产生的巨大突跳或积分饱和带来的滞后。
 */
void Class_PID::Reset()
{
    // 1. 清除积分值
    Integral_Error = 0.0f;

    // 2. 清除历史状态，防止微分(D)和前馈(F)项在复位后的第一帧计算产生跳变
    Pre_Now = 0.0f;
    Pre_Target = 0.0f;
    Pre_Error = 0.0f;
    Pre_Out = 0.0f;

    // 3. 清除当前输出和目标
    Out = 0.0f;
    Target = 0.0f;
    Now = 0.0f;
}

/**
 * @brief PID调整值, 计算周期与D_T相同
 *
 * @return float 输出值
 */
void Class_PID::TIM_Calculate_PeriodElapsedCallback()
{
    // P输出
    float p_out = 0.0f;
    // I输出
    float i_out = 0.0f;
    // D输出
    float d_out = 0.0f;
    // F输出
    float f_out = 0.0f;

    // 误差
    float error = Target - Now;
    // 绝对值误差
    float abs_error = Math_Abs(error);
    // 线性变速积分
    float speed_ratio = 0;
    // 判断死区
    if (abs_error < Dead_Zone)
    {
        Target = Now;
        error = 0.0f;
        abs_error = 0.0f;
    }
    else if (error > 0.0f && abs_error > Dead_Zone)
    {
        error -= Dead_Zone;
    }
    else if (error < 0.0f && abs_error > Dead_Zone)
    {
        error += Dead_Zone;
    }

    // 计算p项

    p_out = K_P * error;

    // 计算i项

    if (I_Variable_Speed_A == 0.0f && I_Variable_Speed_B == 0.0f)
    {
        // 非变速积分
        speed_ratio = 1.0f;
    }
    else
    {
        // 变速积分
        if (abs_error <= I_Variable_Speed_A)
        {
            speed_ratio = 1.0f;
        }
        else if (I_Variable_Speed_A < abs_error && abs_error < I_Variable_Speed_B)
        {
            speed_ratio = (I_Variable_Speed_B - abs_error) / (I_Variable_Speed_B - I_Variable_Speed_A);
        }
        else if (abs_error >= I_Variable_Speed_B)
        {
            speed_ratio = 0.0f;
        }
    }
    // 积分限幅
    if (I_Out_Max != 0.0f)
    {
        Math_Constrain(&Integral_Error, -I_Out_Max / K_I, I_Out_Max / K_I);
    }
    if (I_Separate_Threshold == 0.0f)
    {
        // 没有积分分离
        Integral_Error += speed_ratio * D_T * error;
        i_out = K_I * Integral_Error;
    }
    else
    {
        // 有积分分离
        if (abs_error < I_Separate_Threshold)
        {
            // 不在积分分离区间上
            Integral_Error += speed_ratio * D_T * error;
            i_out = K_I * Integral_Error;
        }
        else
        {
            // 在积分分离区间上
            Integral_Error = 0.0f;
            i_out = 0.0f;
        }
    }

    // 计算d项

    if (D_First == PID_D_First_DISABLE)
    {
        // 没有微分先行
        d_out = K_D * (error - Pre_Error) / D_T;
    }
    else
    {
        // 微分先行使能
        d_out = -K_D * (Now - Pre_Now) / D_T;
    }

    // 计算前馈

    f_out = K_F * (Target - Pre_Target);

    // 计算输出

    Out = p_out + i_out + d_out + f_out;

    // 输出限幅
    if (Out_Max != 0.0f)
    {
        Math_Constrain(&Out, -Out_Max, Out_Max);
    }

    // 善后工作
    Pre_Now = Now;
    Pre_Target = Target;
    Pre_Out = Out;
    Pre_Error = error;
}
