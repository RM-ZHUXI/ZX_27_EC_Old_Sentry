/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_booster_motor.h
  * @brief          : 3508 发射电机封装声明。
  * @date           : 2026/4/8
  ******************************************************************************
  * @attention      : 在基类 3508 之上增加卡尔曼滤波后的转速读取接口，
  *                   供摩擦轮速度闭环直接按 rpm 语义使用。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef RBT_BOOSTER_MOTOR_H
#define RBT_BOOSTER_MOTOR_H

#include "Dji_3508.h"
#include "alg_filter.h"

class Class_Booster_Motor_DJI_3508 : public Motor_Dji_3508
{
public:
    Class_Filter_Kalman Filter_Kalman_Omega;

    void Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID can_Rx_ID,
              Enum_Motor_DJI_Control_Method motor_DJI_Control_Method = Motor_DJI_Control_Method_OMEGA);

    inline float Get_Now_Filter_Omega();
    inline float Get_Now_Filter_RPM();
    inline float Get_Now_RPM();

    void TIM_Calculate_PeriodElapsedCallback() override;

protected:
    void PID_Calculate() override;
};

inline float Class_Booster_Motor_DJI_3508::Get_Now_Filter_Omega()
{
    return Filter_Kalman_Omega.Get_Out();
}

inline float Class_Booster_Motor_DJI_3508::Get_Now_Filter_RPM()
{
    return Filter_Kalman_Omega.Get_Out() * 9.5492966f;
}

inline float Class_Booster_Motor_DJI_3508::Get_Now_RPM()
{
    return Get_Now_Omega() * 9.5492966f;
}

#endif
