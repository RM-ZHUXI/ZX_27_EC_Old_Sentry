/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_booster_motor.cpp
  * @brief          : 3508 发射电机封装实现。
  * @date           : 2026/4/8
  ******************************************************************************
  * @attention      : 未在线时当前模式也不允许继续盲推电流；CURRENT 模式
  *                   下保留外部写入的目标电流，避免与内部速度环打架。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "rbt_booster_motor.h"

void Class_Booster_Motor_DJI_3508::Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID can_Rx_ID, Enum_Motor_DJI_Control_Method motor_DJI_Control_Method)
{
    Motor_Dji_3508::Init(hcan, can_Rx_ID, motor_DJI_Control_Method);
    Filter_Kalman_Omega.Init(60.0f, 0.0f, 8.0f, 0.6f);
}

void Class_Booster_Motor_DJI_3508::TIM_Calculate_PeriodElapsedCallback()
{
    if (Motor_DJI_Status == Motor_DJI_Status_DISABLE)
    {
        Target_Current = 0.0f;
        Out = 0.0f;
        Output();
        Feedforward_Current = 0.0f;
        Feedforward_Omega = 0.0f;
        return;
    }

    Filter_Kalman_Omega.Set_Now(Rx_Data.Now_Omega);
    Filter_Kalman_Omega.TIM_Calculate_PeriodElapsedCallback();

    PID_Calculate();

    float tmp_value = Target_Current + Feedforward_Current;
    Math_Constrain(&tmp_value, -Current_Max, Current_Max);
    Out = tmp_value * Current_To_Out;
    Power_Estimate = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current, Rx_Data.Now_Omega / Gearbox_Rate);
    Output();
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}

void Class_Booster_Motor_DJI_3508::PID_Calculate()
{
    switch (Motor_DJI_Control_Method)
    {
        case Motor_DJI_Control_Method_CURRENT:
            break;

        case Motor_DJI_Control_Method_OMEGA:
            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(Filter_Kalman_Omega.Get_Out());
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();
            Target_Current = PID_Omega.Get_Out();
            break;

        case Motor_DJI_Control_Method_ANGLE:
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Rx_Data.Now_Angle);
            PID_Angle.TIM_Calculate_PeriodElapsedCallback();

            Target_Omega = PID_Angle.Get_Out();
            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(Filter_Kalman_Omega.Get_Out());
            PID_Omega.TIM_Calculate_PeriodElapsedCallback();
            Target_Current = PID_Omega.Get_Out();
            break;

        default:
            Target_Current = 0.0f;
            break;
    }
}
