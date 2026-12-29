/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : DM_4310.h
  * @brief          : DM4310 motor wrapper class.
  * @author         : OpenAI
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Wraps the generic DM motor module into a dedicated 4310
  *                   class to keep code organization consistent with DJI motors.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef C_BOARD_DM_4310_H
#define C_BOARD_DM_4310_H

/* Includes ------------------------------------------------------------------*/
#include "mod_DM_Motor.h"

/**
 * @brief DM4310 控制方法枚举。
 */
enum Enum_DM_4310_Control_Method
{
    DM_4310_CONTROL_METHOD_MIT = 0,
    DM_4310_CONTROL_METHOD_POS_VEL,
    DM_4310_CONTROL_METHOD_VEL,
};

/**
 * @brief DM4310 独立封装类。
 */
class Class_DM_4310 : public Class_DM_Motor_4310
{
public:
    void Init(CAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t master_id = 0);
    void Set_Control_Method(Enum_DM_4310_Control_Method method);
    void Set_MIT_Target(float pos, float vel, float kp, float kd, float torq);
    void Set_PosVel_Target(float pos, float vel);
    void Set_Vel_Target(float vel);
    void Set_Zero_Output(void);
    void Output(void);

private:
    Enum_DM_4310_Control_Method Control_Method = DM_4310_CONTROL_METHOD_MIT;
    Struct_DM_MIT_Param MIT_Target = {};
    Struct_DM_PosVel_Param PosVel_Target = {};
    float Vel_Target = 0.0f;
};

#endif /* C_BOARD_DM_4310_H */
