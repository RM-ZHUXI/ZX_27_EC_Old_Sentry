/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : DM_4310.cpp
  * @brief          : DM4310 motor wrapper class implementation.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : The packet layout and command semantics are migrated from
  *                   the old project Driver/Damiao_motor.*.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "DM_4310.h"

/**
 * @brief 初始化 DM4310 电机对象。
 * @param hcan 绑定的 CAN 句柄。
 * @param motor_id 电机 ID。
 * @param master_id 主控 ID。
 */
void Class_DM_4310::Init(CAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t master_id)
{
    Class_DM_Motor_4310::Init(hcan, motor_id, master_id);
    Control_Method = DM_4310_CONTROL_METHOD_MIT;
    MIT_Target = {};
    PosVel_Target = {};
    Vel_Target = 0.0f;
}

/**
 * @brief 设置 DM4310 控制方法。
 * @param method 控制方法枚举值。
 */
void Class_DM_4310::Set_Control_Method(Enum_DM_4310_Control_Method method)
{
    Control_Method = method;
}

/**
 * @brief 设置 MIT 模式目标。
 */
void Class_DM_4310::Set_MIT_Target(float pos, float vel, float kp, float kd, float torq)
{
    MIT_Target.Pos = pos;
    MIT_Target.Vel = vel;
    MIT_Target.Kp = kp;
    MIT_Target.Kd = kd;
    MIT_Target.Torq = torq;
}

/**
 * @brief 设置位置速度模式目标。
 */
void Class_DM_4310::Set_PosVel_Target(float pos, float vel)
{
    PosVel_Target.Pos = pos;
    PosVel_Target.Vel = vel;
}

/**
 * @brief 设置速度模式目标。
 */
void Class_DM_4310::Set_Vel_Target(float vel)
{
    Vel_Target = vel;
}

/**
 * @brief 将输出清零。
 */
void Class_DM_4310::Set_Zero_Output(void)
{
    MIT_Target = {};
    PosVel_Target = {};
    Vel_Target = 0.0f;
}

/**
 * @brief 根据当前控制方法输出控制指令。
 */
void Class_DM_4310::Output(void)
{
    switch (Control_Method)
    {
        case DM_4310_CONTROL_METHOD_MIT:
            MIT_Ctrl(MIT_Target);
            break;
        case DM_4310_CONTROL_METHOD_POS_VEL:
            PosVel_Ctrl(PosVel_Target);
            break;
        case DM_4310_CONTROL_METHOD_VEL:
            Vel_Ctrl(Vel_Target);
            break;
        default:
            break;
    }
}
