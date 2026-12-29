/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Dji_2006.h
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
// Created by midori on 2025/8/27.
//

#ifndef C_BOARD_DJI_2006_H
#define C_BOARD_DJI_2006_H
#include "main.h"
#include "drv_can.h"
#include "alg_PID.h"
#include "mod_Dji_Motor.h"

/**
 * @brief Reusable, C610无刷电调, 自带电流环, 单片机控制输出电流
 *
 */
class Motor_Dji_2006
{
public:
    // PID角度环控制
    Class_PID PID_Angle;
    // PID角速度环控制
    Class_PID PID_Omega;

    void Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID can_Rx_ID,
        Enum_Motor_DJI_Control_Method motor_DJI_Control_Method = Motor_DJI_Control_Method_OMEGA,
        float gearbox_Rate = 36.0f, float current_Max = 10.0f);

    inline float Get_Current_Max() const;

    inline float Get_Theoretical_Output_Current_Max() const;

    inline Enum_Motor_DJI_Status Get_Status() const;

    inline float Get_Now_Angle() const;

    inline float Get_Now_Omega() const;

    inline float Get_Now_Current() const;

    inline uint8_t Get_Now_Temperature() const;

    inline Enum_Motor_DJI_Control_Method Get_Control_Method() const;

    inline float Get_Target_Angle() const;

    inline float Get_Target_Omega() const;

    inline float Get_Target_Current() const;

    inline float Get_Feedforward_Omega() const;

    inline float Get_Feedforward_Current() const;

    inline void Set_Control_Method(Enum_Motor_DJI_Control_Method motor_DJI_Control_Method);

    inline void Set_Target_Angle(float target_Angle);

    inline void Set_Target_Omega(float target_Omega);

    inline void Set_Target_Current(float target_Current);

    inline void Set_Feedforward_Omega(float feedforward_Omega);

    inline void Set_Feedforward_Current(float feedforward_Current);

    void CAN_RxCpltCallback(uint8_t *Rx_Data);

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_Calculate_PeriodElapsedCallback();

protected:
    /************初始化相关变量****************/

    // 绑定的CAN
    Struct_CAN_Manage_Object *CAN_Manage_Object;
    // 收数据绑定的CAN ID, C6系列0x201~0x208, GM系列0x205~0x20b
    Enum_Motor_DJI_ID CAN_Rx_ID;
    // 发送缓存区
    uint8_t *Tx_Data;
    // 减速比, 默认带减速箱
    float Gearbox_Rate;
    // 最大电流
    float Current_Max;

    /************常量****************/

    // 一圈编码器刻度
    uint16_t Encoder_Num_Per_Round = 8192;

    // 电流到输出的转化系数
    float Current_To_Out = 10000.0f / 10.0f;
    // 理论最大输出电流
    float Theoretical_Output_Current_Max = 10.0f;

    /************内部变量****************/

    // 当前时刻的电机接收flag
    uint32_t Flag = 0;
    // 前一时刻的电机接收flag
    uint32_t Pre_Flag = 0;
    // 输出量
    float Out = 0.0f;

    /************读变量****************/

    // 电机状态
    Enum_Motor_DJI_Status Motor_DJI_Status = Motor_DJI_Status_DISABLE;
    // 电机对外接口信息
    Struct_Motor_DJI_Rx_Data Rx_Data;

    /************读写变量****************/

    // 电机控制方式
    Enum_Motor_DJI_Control_Method Motor_DJI_Control_Method = Motor_DJI_Control_Method_ANGLE;
    // 目标的角度, rad
    float Target_Angle = 0.0f;
    // 目标的速度, rad/s
    float Target_Omega = 0.0f;
    // 目标的电流, A
    float Target_Current = 0.0f;
    // 前馈的速度, rad/s
    float Feedforward_Omega = 0.0f;
    // 前馈的电流, A
    float Feedforward_Current = 0.0f;

    /************内部函数****************/

    void Data_Process();

    void PID_Calculate();

    void Output();
};

/**
 * @brief 获取最大电流
 *
 * @return float 最大电流
 */
inline float Motor_Dji_2006::Get_Current_Max() const
{
    return (Current_Max);
}

/**
 * @brief 获取理论最大输出电流
 *
 * @return float 理论最大输出电流
 */
inline float Motor_Dji_2006::Get_Theoretical_Output_Current_Max() const
{
    return (Theoretical_Output_Current_Max);
}

/**
 * @brief 获取电机状态
 *
 * @return Enum_Motor_DJI_Status 电机状态
 */
inline Enum_Motor_DJI_Status Motor_Dji_2006::Get_Status() const {
    return (Motor_DJI_Status);
}

/**
 * @brief 获取当前的角度, rad
 *
 * @return float 当前的角度, rad
 */
inline float Motor_Dji_2006::Get_Now_Angle() const
{
    return (Rx_Data.Now_Angle);
}

/**
 * @brief 获取当前的速度, rad/s
 *
 * @return float 当前的速度, rad/s
 */
inline float Motor_Dji_2006::Get_Now_Omega() const
{
    return (Rx_Data.Now_Omega);
}

/**
 * @brief 获取当前的电流, A
 *
 * @return 当前的电流, A
 */
inline float Motor_Dji_2006::Get_Now_Current() const
{
    return (Rx_Data.Now_Current);
}

/**
 * @brief 获取当前的温度, K
 *
 * @return uint8_t 当前的温度, K
 */
inline uint8_t Motor_Dji_2006::Get_Now_Temperature() const
{
    return (Rx_Data.Now_Temperature);
}

/**
 * @brief 获取电机控制方式
 *
 * @return Enum_Motor_DJI_Control_Method 电机控制方式
 */
inline Enum_Motor_DJI_Control_Method Motor_Dji_2006::Get_Control_Method() const {
    return (Motor_DJI_Control_Method);
}

/**
 * @brief 获取目标的角度, rad
 *
 * @return float 目标的角度, rad
 */
inline float Motor_Dji_2006::Get_Target_Angle() const
{
    return (Target_Angle);
}

/**
 * @brief 获取目标的速度, rad/s
 *
 * @return float 目标的速度, rad/s
 */
inline float Motor_Dji_2006::Get_Target_Omega() const
{
    return (Target_Omega);
}

/**
 * @brief 获取目标的电流
 *
 * @return float 目标的电流
 */
inline float Motor_Dji_2006::Get_Target_Current() const
{
    return (Target_Current);
}

/**
 * @brief 获取前馈的速度, rad/s
 *
 * @return float 前馈的速度, rad/s
 */
inline float Motor_Dji_2006::Get_Feedforward_Omega() const
{
    return (Feedforward_Omega);
}

/**
 * @brief 获取前馈的电流, A
 *
 * @return float 前馈的电流, A
 */
inline float Motor_Dji_2006::Get_Feedforward_Current() const
{
    return (Feedforward_Current);
}

/**
 * @brief 设定电机控制方式
 *
 * @param motor_DJI_Control_Method 电机控制方式
 */
inline void Motor_Dji_2006::Set_Control_Method(Enum_Motor_DJI_Control_Method motor_DJI_Control_Method)
{
    Motor_DJI_Control_Method = motor_DJI_Control_Method;
}

/**
 * @brief 设定目标的角度, rad
 *
 * @param target_Angle 目标的角度, rad
 */
inline void Motor_Dji_2006::Set_Target_Angle(float target_Angle)
{
    Target_Angle = target_Angle;
}

/**
 * @brief 设定目标的速度, rad/s
 *
 * @param target_Omega 目标的速度, rad/s
 */
inline void Motor_Dji_2006::Set_Target_Omega(float target_Omega)
{
    Target_Omega = target_Omega;
}

/**
 * @brief 设定目标的电流, A
 *
 * @param target_Current 目标的电流, A
 */
inline void Motor_Dji_2006::Set_Target_Current(float target_Current)
{
    Target_Current = target_Current;
}

/**
 * @brief 设定前馈的速度, rad/s
 *
 * @param feedforward_Omega 前馈的速度, rad/s
 */
inline void Motor_Dji_2006::Set_Feedforward_Omega(float feedforward_Omega)
{
    Feedforward_Omega = feedforward_Omega;
}

/**
 * @brief 设定前馈的电流, A
 *
 * @param feedforward_Current 前馈的电流, A
 */
inline void Motor_Dji_2006::Set_Feedforward_Current(float feedforward_Current)
{
    Feedforward_Current = feedforward_Current;
}

#endif //C_BOARD_DJI_2006_H