/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_DM_Motor.cpp
  * @brief          : Generic Damiao motor module implementation.
  * @author         : CHAOS
  * @date           : 2026/4/12
  * @version        : v1.2
  ******************************************************************************
  * @attention      : Feedback unpacking, total-angle accumulation and command
  *                   packet layout are migrated from the old project.
  *                   MIT 模式下的位置/速度/力矩映射范围与调试助手参数保持一致。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "mod_DM_Motor.h"
#include <cmath>

namespace
{
static float Clamp_Value(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}
}

/**
 * @brief 初始化达妙电机对象。
 * @param hcan 绑定的 CAN 句柄。
 * @param motor_id 电机 ID。
 * @param master_id 主机 ID。
 */
void Class_DM_Motor::Init(CAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t master_id)
{
    CAN_Handler = hcan;
    Motor_Id = motor_id;
    Master_Id = master_id;
}

/**
 * @brief 设置 MIT 模式映射范围。
 * @param limit 与调试助手一致的 P_MAX / V_MAX / T_MAX 范围。
 */
void Class_DM_Motor::Set_MIT_Limit(const Struct_DM_MIT_Limit &limit)
{
    MIT_Limit = limit;
}

/**
 * @brief 浮点转无符号整型。
 */
int Class_DM_Motor::Float_To_Uint(float x_float, float x_min, float x_max, int bits)
{
    if (bits <= 0)
    {
        return 0;
    }

    if (x_max < x_min)
    {
        const float tmp = x_min;
        x_min = x_max;
        x_max = tmp;
    }

    x_float = Clamp_Value(x_float, x_min, x_max);
    const float span = x_max - x_min;
    if (span <= 0.0f)
    {
        return 0;
    }

    return static_cast<int>((x_float - x_min) * ((float)((1 << bits) - 1)) / span);
}

/**
 * @brief 无符号整型转浮点。
 */
float Class_DM_Motor::Uint_To_Float(int x_int, float x_min, float x_max, int bits)
{
    if (bits <= 0)
    {
        return x_min;
    }

    if (x_max < x_min)
    {
        const float tmp = x_min;
        x_min = x_max;
        x_max = tmp;
    }

    const float span = x_max - x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + x_min;
}

/**
 * @brief 发送达妙电机使能命令。
 */
void Class_DM_Motor::Enable()
{
    uint8_t tx[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
    if (CAN_Handler != nullptr) CAN_Send_Data(CAN_Handler, Motor_Id + 0x200, tx, 8);
}

/**
 * @brief 发送达妙电机失能命令。
 */
void Class_DM_Motor::Disable()
{
    uint8_t tx[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
    if (CAN_Handler != nullptr) CAN_Send_Data(CAN_Handler, Motor_Id + 0x200, tx, 8);
}

/**
 * @brief 清除达妙电机错误。
 */
void Class_DM_Motor::Clear_Error()
{
    uint8_t tx[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB};
    if (CAN_Handler != nullptr) CAN_Send_Data(CAN_Handler, Motor_Id, tx, 8);
}

/**
 * @brief 保存达妙电机零点。
 */
void Class_DM_Motor::Save_Zero_Point()
{
    uint8_t tx[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE};
    if (CAN_Handler != nullptr) CAN_Send_Data(CAN_Handler, Motor_Id, tx, 8);
}

/**
 * @brief 发送 MIT 模式控制命令。
 * @param param MIT 控制参数。
 */
void Class_DM_Motor::MIT_Ctrl(const Struct_DM_MIT_Param &param)
{
    if (CAN_Handler == nullptr) return;

    const int pos = Float_To_Uint(param.Pos,  MIT_Limit.Pos_Min,  MIT_Limit.Pos_Max, 16);
    const int vel = Float_To_Uint(param.Vel,  MIT_Limit.Vel_Min,  MIT_Limit.Vel_Max, 12);
    const int kp  = Float_To_Uint(param.Kp, 0.0f, 500.0f, 12);
    const int kd  = Float_To_Uint(param.Kd, 0.0f, 5.0f, 12);
    const int tq  = Float_To_Uint(param.Torq, MIT_Limit.Torq_Min, MIT_Limit.Torq_Max, 12);

    uint8_t tx[8];
    tx[0] = static_cast<uint8_t>(pos >> 8);
    tx[1] = static_cast<uint8_t>(pos & 0xFF);
    tx[2] = static_cast<uint8_t>(vel >> 4);
    tx[3] = static_cast<uint8_t>(((vel & 0xF) << 4) | (kp >> 8));
    tx[4] = static_cast<uint8_t>(kp & 0xFF);
    tx[5] = static_cast<uint8_t>(kd >> 4);
    tx[6] = static_cast<uint8_t>(((kd & 0xF) << 4) | (tq >> 8));
    tx[7] = static_cast<uint8_t>(tq & 0xFF);
    CAN_Send_Data(CAN_Handler, Motor_Id + DM_MOTOR_MIT_MODE_ID, tx, 8);
}

/**
 * @brief 发送位置速度模式命令。
 * @param param 位置速度参数。
 */
void Class_DM_Motor::PosVel_Ctrl(const Struct_DM_PosVel_Param &param)
{
    if (CAN_Handler == nullptr) return;
    uint8_t tx[8];
    std::memcpy(&tx[0], &param.Pos, 4);
    std::memcpy(&tx[4], &param.Vel, 4);
    CAN_Send_Data(CAN_Handler, Motor_Id + DM_MOTOR_POS_VEL_MODE_ID, tx, 8);
}

/**
 * @brief 发送速度模式命令。
 * @param vel 目标速度。
 */
void Class_DM_Motor::Vel_Ctrl(float vel)
{
    if (CAN_Handler == nullptr) return;
    uint8_t tx[4];
    std::memcpy(tx, &vel, 4);
    CAN_Send_Data(CAN_Handler, Motor_Id + DM_MOTOR_VEL_MODE_ID, tx, 4);
}


/**
 * @brief 判断标准帧ID是否属于当前电机反馈帧。
 * @param std_id 收到的标准帧ID。
 * @return true 属于当前电机反馈。
 * @return false 非当前电机反馈。
 */
bool Class_DM_Motor::Is_Feedback_ID(uint16_t std_id) const
{
    return (std_id == Master_Id) || (std_id == Motor_Id) || (std_id == (Motor_Id + DM_MOTOR_VEL_MODE_ID));
}

/**
 * @brief 处理达妙电机回传数据。
 * @param rx_data 原始 8 字节反馈。
 * @param len 数据长度。
 * @note  这里就是旧工程 Motor_Data 中达妙电机回传数据迁移后的主要位置。
 */
void Class_DM_Motor::CAN_RxCpltCallback(uint8_t *rx_data, uint16_t len)
{
    if (rx_data == nullptr || len < 6) return;

    Data.Err = static_cast<uint8_t>((rx_data[0] >> 4) & 0x0F);
    const uint16_t p_int = (rx_data[1] << 8) | rx_data[2];
    const uint16_t v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
    const uint16_t t_int = ((rx_data[4] & 0x0F) << 8) | rx_data[5];

    const float pos_rad = Uint_To_Float(p_int, MIT_Limit.Pos_Min, MIT_Limit.Pos_Max, 16);
    Data.Pos = pos_rad / 3.1415926f * 180.0f;
    Data.Vel = Uint_To_Float(v_int, MIT_Limit.Vel_Min, MIT_Limit.Vel_Max, 12);
    Data.Torq = Uint_To_Float(t_int, MIT_Limit.Torq_Min, MIT_Limit.Torq_Max, 12);
    if (len >= 8)
    {
        Data.T_MOS = rx_data[6];
        Data.T_Rotor = rx_data[7];
    }
    Data.Last_Rx_Tick = HAL_GetTick();

    const float bias = Data.Pos - Last_Pos_Deg;
    Last_Pos_Deg = Data.Pos;
    if (bias > 180.0f) Data.Cycles--;
    if (bias < -180.0f) Data.Cycles++;
    Data.Angle_Total = static_cast<double>(Data.Pos) + 360.0 * Data.Cycles;
}
