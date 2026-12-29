/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_DM_Motor.h
  * @brief          : Generic Damiao motor module.
  * @author         : CHAOS
  * @date           : 2026/4/12
  * @version        : v1.2
  ******************************************************************************
  * @attention      : This file absorbs the old Driver/Damiao_motor.* data
  *                   layout and command packing logic, and also carries the
  *                   old Motor_Data style feedback accumulation for DM motors.
  *                   MIT 映射范围已改为可配置，便于与调试助手中的
  *                   P_MAX / V_MAX / T_MAX 保持一致。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef C_BOARD_DM_MOTOR_H
#define C_BOARD_DM_MOTOR_H

/* Includes ------------------------------------------------------------------*/
#include "drv_can.h"
#include <cstdint>
#include <cstring>

/* Exported macros -----------------------------------------------------------*/
#define DM_MOTOR_MIT_MODE_ID       0x000
#define DM_MOTOR_POS_VEL_MODE_ID   0x100
#define DM_MOTOR_VEL_MODE_ID       0x200
#define DM_MOTOR_FORCE_POS_MODE_ID 0x300

/* Exported types ------------------------------------------------------------*/
struct Struct_DM_MIT_Param
{
    float Pos = 0.0f;
    float Vel = 0.0f;
    float Kp = 0.0f;
    float Kd = 0.0f;
    float Torq = 0.0f;
};

struct Struct_DM_MIT_Limit
{
    float Pos_Min = -3.1415926f;
    float Pos_Max =  3.1415926f;
    float Vel_Min = -30.0f;
    float Vel_Max =  30.0f;
    float Torq_Min = -10.0f;
    float Torq_Max =  10.0f;
};

struct Struct_DM_PosVel_Param
{
    float Pos = 0.0f;
    float Vel = 0.0f;
};

/**
 * @brief 达妙电机反馈数据。
 * @note  该结构即旧工程 Motor_Data 中与达妙电机相关反馈量的落点。
 */
struct Struct_DM_Motor_Data
{
    float Pos = 0.0f;
    float Vel = 0.0f;
    float Torq = 0.0f;
    int16_t Cycles = 0;
    double Angle_Total = 0.0;
    uint8_t Err = 0;
    uint8_t T_MOS = 0;
    uint8_t T_Rotor = 0;
    uint32_t Last_Rx_Tick = 0;
};

class Class_DM_Motor
{
public:
    void Init(CAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t master_id = 0);
    void Enable();
    void Disable();
    void Clear_Error();
    void MIT_Ctrl(const Struct_DM_MIT_Param &param);
    void PosVel_Ctrl(const Struct_DM_PosVel_Param &param);
    void Vel_Ctrl(float vel);
    void Save_Zero_Point();
    void Set_MIT_Limit(const Struct_DM_MIT_Limit &limit);
    void CAN_RxCpltCallback(uint8_t *rx_data, uint16_t len = 8);

    inline const Struct_DM_Motor_Data &Get_Data() const { return Data; }
    inline const Struct_DM_MIT_Limit &Get_MIT_Limit() const { return MIT_Limit; }
    inline float Get_Now_Angle() const { return static_cast<float>(Data.Angle_Total); }
    inline float Get_Now_Vel() const { return Data.Vel; }
    inline float Get_Now_Torq() const { return Data.Torq; }
    inline uint8_t Get_Err() const { return Data.Err; }
    inline uint8_t Get_T_MOS() const { return Data.T_MOS; }
    inline uint8_t Get_T_Rotor() const { return Data.T_Rotor; }
    inline uint32_t Get_Last_Rx_Tick() const { return Data.Last_Rx_Tick; }
    inline uint16_t Get_Motor_Id() const { return Motor_Id; }
    inline uint16_t Get_Master_Id() const { return Master_Id; }
    bool Is_Feedback_ID(uint16_t std_id) const;

    static int Float_To_Uint(float x_float, float x_min, float x_max, int bits);
    static float Uint_To_Float(int x_int, float x_min, float x_max, int bits);

protected:
    CAN_HandleTypeDef *CAN_Handler = nullptr;
    uint16_t Motor_Id = 1;
    uint16_t Master_Id = 0;
    Struct_DM_Motor_Data Data = {};
    Struct_DM_MIT_Limit MIT_Limit = {};
    float Last_Pos_Deg = 0.0f;
};

class Class_DM_Motor_4310 : public Class_DM_Motor
{
};

class Class_DM_Motor_3507 : public Class_DM_Motor
{
};

#endif // C_BOARD_DM_MOTOR_H
