/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Dji_6020.h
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

#ifndef C_BOARD_DJI_6020_H
#define C_BOARD_DJI_6020_H

#include "main.h"
#include "drv_can.h"
#include "alg_PID.h"
#include "mod_Dji_Motor.h"

/**
 *@brief class_dji_6020
 *
 */
class Motor_Dji_6020 {
private:

    /************初始化相关变量****************/
    // 绑定的CAN
    Struct_CAN_Manage_Object *CAN_Manage_Object = nullptr;
    // 收数据绑定的CAN ID, C6系列0x201~0x208, GM系列0x205~0x20b
    Enum_Motor_DJI_ID CAN_Rx_ID;
    // 发送缓存区
    uint8_t *Tx_Data = nullptr;
    // 编码器偏移
    int32_t Encoder_Offset = 0;
    // 电机驱动方式
    Enum_Motor_DJI_GM6020_Driver_Version Driver_Version = Motor_DJI_GM6020_Driver_Version_DEFAULT;
    // 是否开启功率控制
    Enum_Motor_DJI_Power_Limit_Status Power_Limit_Status;
    // 最大电压
    float Voltage_Max;
    // 最大电流
    float Current_Max;
    /************常量****************/
    // 功率计算系数
    float Power_K_0 = 0.8130f;
    float Power_K_1 = -0.0005f;
    float Power_K_2 = 6.0021f;
    float Power_A = 1.3715f;
    // 一圈编码器刻度
    uint16_t Encoder_Num_Per_Round = 8192;
    // 电压到输出的转化系数
    float Voltage_To_Out = 25000.0f / 24.0f;
    // 电流到输出的转化系数
    float Current_To_Out = 16384.0f / 3.0f;
    // 理论最大输出电压
    float Theoretical_Output_Voltage_Max = 24.0f;
    // 理论最大输出电流
    float Theoretical_Output_Current_Max = 3.0f;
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
    // 下一时刻的功率估计值, W
    float Power_Estimate;
    /************读写变量****************/
    // 电机控制方式
    Enum_Motor_DJI_Control_Method Motor_DJI_Control_Method = Motor_DJI_Control_Method_ANGLE;
    // 目标的角度, rad
    float Target_Angle = 0.0f;
    // 目标的速度, rad/s
    float Target_Omega = 0.0f;
    // 目标的电流, A
    float Target_Current = 0.0f;
    // 目标的电压, V
    float Target_Voltage = 0.0f;
    // 前馈的速度, rad/s
    float Feedforward_Omega = 0.0f;
    // 前馈的电流, A
    float Feedforward_Current = 0.0f;
    // 前馈的电压, V
    float Feedforward_Voltage = 0.0f;

    // 功率衰减因数
    float Power_Factor = 1.0f;
    /************内部函数****************/
    void Data_Process();

    void PID_Calculate();

    void Power_Limit_Control();

    void Output();

public:
    // PID角度环控制
    Class_PID PID_Angle;
    // PID角速度环控制
    Class_PID PID_Omega;
    // PID电流环控制
    Class_PID PID_Current;

    void Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID can_Rx_ID,
        Enum_Motor_DJI_Control_Method motor_DJI_Control_Method = Motor_DJI_Control_Method_ANGLE,
        int32_t encoder_Offset = 0,
        Enum_Motor_DJI_GM6020_Driver_Version drive_Version = Motor_DJI_GM6020_Driver_Version_DEFAULT,
        Enum_Motor_DJI_Power_Limit_Status power_Limit_Status = Motor_DJI_Power_Limit_Status_DISABLE,
        float voltage_Max = 24.0f, float current_Max = 3.0f);

    inline float Get_Voltage_Max() const;

    inline float Get_Current_Max() const;

    inline float Get_Power_K_0() const;

    inline float Get_Power_K_1() const;

    inline float Get_Power_K_2() const;

    inline float Get_Power_A() const;

    inline float Get_Theoretical_Output_Voltage_Max() const;

    inline float Get_Theoretical_Output_Current_Max() const;

    inline Enum_Motor_DJI_Status Get_Status() const;

    inline float Get_Now_Angle() const;

    inline float Get_Now_Omega() const;

    inline float Get_Now_Current() const;

    inline float Get_Now_Temperature() const;

    inline float Get_Now_Power() const;

    inline float Get_Power_Estimate() const;

    inline Enum_Motor_DJI_Control_Method Get_Control_Method() const;

    inline float Get_Target_Angle() const;

    inline float Get_Target_Omega() const;

    inline float Get_Target_Current() const;

    inline float Get_Target_Voltage() const;

    inline float Get_Feedforward_Omega() const;

    inline float Get_Feedforward_Current() const;

    inline float Get_Feedforward_Voltage() const;

    inline float Get_Power_Factor() const;

    inline void Set_Control_Method(Enum_Motor_DJI_Control_Method motor_DJI_Control_Method);

    inline void Set_Target_Angle(float target_Angle);

    inline void Set_Target_Omega(float target_Omega);

    inline void Set_Target_Current(float target_Current);

    inline void Set_Target_Voltage(float voltage);

    inline void Set_Feedforward_Omega(float feedforward_Omega);

    inline void Set_Feedforward_Current(float feedforward_Current);

    inline void Set_Feedforward_Voltage(float feedforward_Voltage);

    inline void Set_Power_Factor(float power_Factor);

    void CAN_RxCpltCallback(uint8_t *Rx_Data);

    void TIM_100ms_Alive_PeriodElapsedCallback();

    void TIM_Calculate_PeriodElapsedCallback();

    void TIM_Power_Limit_After_Calculate_PeriodElapsedCallback();

};

/**
 * @brief 获取最大电压
 *
 * @return float 最大电压
 */
inline float Motor_Dji_6020::Get_Voltage_Max() const
{
    return (Voltage_Max);
}

/**
 * @brief 获取最大电流
 *
 * @return float 最大电流
 */
inline float Motor_Dji_6020::Get_Current_Max() const
{
    return (Current_Max);
}

/**
 * @brief 获取功率计算系数
 *
 * @return float 功率计算系数
 */
inline float Motor_Dji_6020::Get_Power_K_0() const
{
    return (Power_K_0);
}

/**
 * @brief 获取功率计算系数
 *
 * @return float 功率计算系数
 */
inline float Motor_Dji_6020::Get_Power_K_1() const
{
    return (Power_K_1);
}

/**
 * @brief 获取功率计算系数
 *
 * @return float 功率计算系数
 */
inline float Motor_Dji_6020::Get_Power_K_2() const
{
    return (Power_K_2);
}

/**
 * @brief 获取功率计算系数
 *
 * @return float 功率计算系数
 */
inline float Motor_Dji_6020::Get_Power_A() const
{
    return (Power_A);
}

/**
 * @brief 获取理论最大输出电压
 *
 * @return float 理论最大输出电压
 */
inline float Motor_Dji_6020::Get_Theoretical_Output_Voltage_Max() const
{
    return (Theoretical_Output_Voltage_Max);
}

/**
 * @brief 获取理论最大输出电流
 *
 * @return float 理论最大输出电流
 */
inline float Motor_Dji_6020::Get_Theoretical_Output_Current_Max() const
{
    return (Theoretical_Output_Current_Max);
}

/**
 * @brief 获取电机状态
 *
 * @return Enum_Motor_DJI_Status 电机状态
 */
inline Enum_Motor_DJI_Status Motor_Dji_6020::Get_Status() const {
    return (Motor_DJI_Status);
}

/**
 * @brief 获取当前的角度, rad
 *
 * @return float 当前的角度, rad
 */
inline float Motor_Dji_6020::Get_Now_Angle() const
{
    return (Rx_Data.Now_Angle);
}

/**
 * @brief 获取当前的速度, rad/s
 *
 * @return float 当前的速度, rad/s
 */
inline float Motor_Dji_6020::Get_Now_Omega() const
{
    return (Rx_Data.Now_Omega);
}

/**
 * @brief 获取当前的电流, A
 *
 * @return 当前的电流, A
 */
inline float Motor_Dji_6020::Get_Now_Current() const
{
    return (Rx_Data.Now_Current);
}

/**
 * @brief 获取当前的温度, K
 *
 * @return float 当前的温度, K
 */
inline float Motor_Dji_6020::Get_Now_Temperature() const
{
    return (Rx_Data.Now_Temperature);
}

/**
 * @brief 获取当前的功率, W
 *
 * @return float 当前的功率, W
 */
inline float Motor_Dji_6020::Get_Now_Power() const
{
    return (Rx_Data.Now_Power);
}

/**
 * @brief 获取下一时刻的功率估计值, W
 *
 * @return float 下一时刻的功率估计值, W
 */
inline float Motor_Dji_6020::Get_Power_Estimate() const
{
    return (Power_Estimate);
}

/**
 * @brief 获取电机控制方式
 *
 * @return Enum_Motor_DJI_Control_Method 电机控制方式
 */
inline Enum_Motor_DJI_Control_Method Motor_Dji_6020::Get_Control_Method() const {
    return (Motor_DJI_Control_Method);
}

/**
 * @brief 获取目标的角度, rad
 *
 * @return float 目标的角度, rad
 */
inline float Motor_Dji_6020::Get_Target_Angle() const
{
    return (Target_Angle);
}

/**
 * @brief 获取目标的速度, rad/s
 *
 * @return float 目标的速度, rad/s
 */
inline float Motor_Dji_6020::Get_Target_Omega() const
{
    return (Target_Omega);
}

/**
 * @brief 获取目标的电流
 *
 * @return float 目标的电流
 */
inline float Motor_Dji_6020::Get_Target_Current() const
{
    return (Target_Current);
}

/**
 * @brief 获取输出量
 *
 * @return float 输出量
 */
inline float Motor_Dji_6020::Get_Target_Voltage() const
{
    return (Target_Voltage);
}

/**
 * @brief 获取前馈的速度, rad/s
 *
 * @return float 前馈的速度, rad/s
 */
inline float Motor_Dji_6020::Get_Feedforward_Omega() const
{
    return (Feedforward_Omega);
}

/**
 * @brief 获取前馈的电流, A
 *
 * @return float 前馈的电流, A
 */
inline float Motor_Dji_6020::Get_Feedforward_Current() const
{
    return (Feedforward_Current);
}

/**
 * @brief 获取前馈的电压, V
 *
 * @return float 前馈的电压, V
 */
inline float Motor_Dji_6020::Get_Feedforward_Voltage() const
{
    return (Feedforward_Voltage);
}

/**
 * @brief 获取功率衰减因数
 *
 * @return float 功率衰减因数
 */
inline float Motor_Dji_6020::Get_Power_Factor() const
{
    return (Power_Factor);
}

/**
 * @brief 设定电机控制方式
 *
 * @param motor_DJI_Control_Method 电机控制方式
 */
inline void Motor_Dji_6020::Set_Control_Method(Enum_Motor_DJI_Control_Method motor_DJI_Control_Method)
{
    Motor_DJI_Control_Method = motor_DJI_Control_Method;
}

/**
 * @brief 设定目标的角度, rad
 *
 * @param target_Angle 目标的角度, rad
 */
inline void Motor_Dji_6020::Set_Target_Angle(float target_Angle)
{
    Target_Angle = target_Angle;
}

/**
 * @brief 设定目标的速度, rad/s
 *
 * @param target_Omega 目标的速度, rad/s
 */
inline void Motor_Dji_6020::Set_Target_Omega(float target_Omega)
{
    Target_Omega = target_Omega;
}

/**
 * @brief 设定目标的电流
 *
 * @param target_Current 目标的电流
 */
inline void Motor_Dji_6020::Set_Target_Current(float target_Current)
{
    Target_Current = target_Current;
}

/**
 * @brief 设定输出量
 *
 * @param voltage
 */
inline void Motor_Dji_6020::Set_Target_Voltage(float voltage)
{
    Target_Voltage = voltage;
}

/**
 * @brief 设定前馈的速度, rad/s
 *
 * @param feedforward_Omega 前馈的速度, rad/s
 */
inline void Motor_Dji_6020::Set_Feedforward_Omega(float feedforward_Omega)
{
    Feedforward_Omega = feedforward_Omega;
}

/**
 * @brief 设定前馈的电流, A
 *
 * @param feedforward_Current 前馈的电流, A
 */
inline void Motor_Dji_6020::Set_Feedforward_Current(float feedforward_Current)
{
    Feedforward_Current = feedforward_Current;
}

/**
 * @brief 设定前馈的电压, V
 *
 * @param feedforward_Voltage 前馈的电压, V
 */
inline void Motor_Dji_6020::Set_Feedforward_Voltage(float feedforward_Voltage)
{
    Feedforward_Voltage = feedforward_Voltage;
}

/**
 * @brief 设定功率衰减因数
 *
 * @param power_Factor 功率衰减因数
 */
inline void Motor_Dji_6020::Set_Power_Factor(float power_Factor)
{
    Power_Factor = power_Factor;
}


#endif //C_BOARD_DJI_6020_H