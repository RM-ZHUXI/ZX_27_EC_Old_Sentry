/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Dji_6020.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "Dji_6020.h"

/**
 *
 * @param hcan
 * @param can_Rx_ID
 * @param motor_DJI_Control_Method
 * @param encoder_Offset
 * @param drive_Version
 * @param power_Limit_Status
 * @param voltage_Max
 * @param current_Max
 */
void Motor_Dji_6020::Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID can_Rx_ID,
                          Enum_Motor_DJI_Control_Method motor_DJI_Control_Method, int32_t encoder_Offset,
                          Enum_Motor_DJI_GM6020_Driver_Version drive_Version,
                          Enum_Motor_DJI_Power_Limit_Status power_Limit_Status,
                          float voltage_Max, float current_Max) {
    if (hcan->Instance == CAN1)
    {
        CAN_Manage_Object = &CAN1_Manage_Object;
    }
    else if (hcan->Instance == CAN2)
    {
        CAN_Manage_Object = &CAN2_Manage_Object;
    }
    CAN_Rx_ID = can_Rx_ID;
    Motor_DJI_Control_Method = motor_DJI_Control_Method;
    Encoder_Offset = encoder_Offset;
    Driver_Version = drive_Version;
    Power_Limit_Status = power_Limit_Status;
    Voltage_Max = voltage_Max;
    Current_Max = current_Max;
    Tx_Data = allocate_tx_data(hcan, can_Rx_ID, drive_Version);
}

/**
 * @brief CAN通信接收回调函数
 *
 * @param Rx_Data 接收的数据
 */
void Motor_Dji_6020::CAN_RxCpltCallback(uint8_t *Rx_Data)
{
    // 滑动窗口, 判断电机是否在线
    Flag += 1;

    Data_Process();
}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 *
 */
void Motor_Dji_6020::TIM_100ms_Alive_PeriodElapsedCallback()
{
    // 判断该时间段内是否接收过电机数据
    if (Flag == Pre_Flag)
    {
        // 电机断开连接
        Motor_DJI_Status = Motor_DJI_Status_DISABLE;
        PID_Angle.Set_Integral_Error(0.0f);
        PID_Omega.Set_Integral_Error(0.0f);
        PID_Current.Set_Integral_Error(0.0f);
    }
    else
    {
        // 电机保持连接
        Motor_DJI_Status = Motor_DJI_Status_ENABLE;
    }
    Pre_Flag = Flag;
}

/**
 * @brief TIM定时器中断计算回调函数, 计算周期取决于电机反馈周期
 *
 */
void Motor_Dji_6020::TIM_Calculate_PeriodElapsedCallback()
{
    PID_Calculate();

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = Target_Voltage + Feedforward_Voltage;
        Math_Constrain(&tmp_value, -Voltage_Max, Voltage_Max);
        Out = tmp_value * Voltage_To_Out;
    }
    else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = Target_Current + Feedforward_Current;
        Math_Constrain(&tmp_value, -Current_Max, Current_Max);
        Out = tmp_value * Current_To_Out;
    }

    // 计算功率估计值
   // Power_Estimate = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current, Rx_Data.Now_Omega);

    Output();

    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE)
    {
        Feedforward_Voltage = 0.0f;
        Feedforward_Current = 0.0f;
        Feedforward_Omega = 0.0f;
    }
}

/**
 * @brief TIM定时器中断功率控制善后计算回调函数, 计算周期取决于电机反馈周期
 *
 */
void Motor_Dji_6020::TIM_Power_Limit_After_Calculate_PeriodElapsedCallback()
{
    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE)
    {
        Power_Limit_Control();
    }

    if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = Target_Voltage + Feedforward_Voltage;
        Math_Constrain(&tmp_value, -Voltage_Max, Voltage_Max);
        Out = tmp_value * Voltage_To_Out;
    }
    else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = Target_Current + Feedforward_Current;
        Math_Constrain(&tmp_value, -Current_Max, Current_Max);
        Out = tmp_value * Current_To_Out;
    }

    Output();

    Feedforward_Voltage = 0.0f;
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}


/**
 * @brief 数据处理过程
 *
 */
void Motor_Dji_6020::Data_Process()
{
    // 数据处理过程
    int16_t delta_encoder;
    uint16_t tmp_encoder;
    int16_t tmp_omega, tmp_current;
    Struct_Motor_DJI_CAN_Rx_Data *tmp_buffer = (Struct_Motor_DJI_CAN_Rx_Data *) CAN_Manage_Object->Rx_Buffer.Data;

    // 处理大小端
    Math_Endian_Reverse_16((void *) &tmp_buffer->Encoder_Reverse, (void *) &tmp_encoder);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Omega_Reverse, (void *) &tmp_omega);
    Math_Endian_Reverse_16((void *) &tmp_buffer->Current_Reverse, (void *) &tmp_current);

    // 计算圈数与总编码器值
    delta_encoder = tmp_encoder - Rx_Data.Pre_Encoder;
    if (delta_encoder < -Encoder_Num_Per_Round / 2)
    {
        // 正方向转过了一圈
        Rx_Data.Total_Round++;
    }
    else if (delta_encoder > Encoder_Num_Per_Round / 2)
    {
        // 反方向转过了一圈
        Rx_Data.Total_Round--;
    }
    Rx_Data.Total_Encoder = Rx_Data.Total_Round * Encoder_Num_Per_Round + tmp_encoder + Encoder_Offset;

    // 计算电机本身信息
    Rx_Data.Now_Angle = static_cast<float>(Rx_Data.Total_Encoder) / static_cast<float>(Encoder_Num_Per_Round) * 2.0f * PI;
    Rx_Data.Now_Omega = static_cast<float>(tmp_omega) * RPM_TO_RADPS;
    Rx_Data.Now_Current = static_cast<float>(tmp_current) / Current_To_Out;
    Rx_Data.Now_Temperature = tmp_buffer->Temperature + CELSIUS_TO_KELVIN;
    Rx_Data.Now_Power = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Rx_Data.Now_Current, Rx_Data.Now_Omega);

    // 存储预备信息
    Rx_Data.Pre_Encoder = tmp_encoder;
}

/**
 * @brief 计算PID
 *
 */
void Motor_Dji_6020::PID_Calculate()
{
    switch (Motor_DJI_Control_Method)
    {
        case (Motor_DJI_Control_Method_VOLTAGE):
        {
            if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {

            }
            else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                Target_Voltage = 0.0f;
                Target_Current = 0.0f;
            }

            break;
        }
        case (Motor_DJI_Control_Method_CURRENT):
        {
            if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                PID_Current.Set_Target(Target_Current + Feedforward_Current);
                PID_Current.Set_Now(Rx_Data.Now_Current);
                PID_Current.TIM_Calculate_PeriodElapsedCallback();

                Target_Voltage = PID_Current.Get_Out();
            }
            else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {

            }

            break;
        }
        case (Motor_DJI_Control_Method_OMEGA):
        {
            if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
                PID_Omega.Set_Now(Rx_Data.Now_Omega);
                PID_Omega.TIM_Calculate_PeriodElapsedCallback();

                Target_Current = PID_Omega.Get_Out();

                PID_Current.Set_Target(Target_Current + Feedforward_Current);
                PID_Current.Set_Now(Rx_Data.Now_Current);
                PID_Current.TIM_Calculate_PeriodElapsedCallback();

                Target_Voltage = PID_Current.Get_Out();
            }
            else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
                PID_Omega.Set_Now(Rx_Data.Now_Omega);
                PID_Omega.TIM_Calculate_PeriodElapsedCallback();

                Target_Current = PID_Omega.Get_Out();
            }

            break;
        }
        case (Motor_DJI_Control_Method_ANGLE):
        {
            if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                PID_Angle.Set_Target(Target_Angle);
                PID_Angle.Set_Now(Rx_Data.Now_Angle);
                PID_Angle.TIM_Calculate_PeriodElapsedCallback();

                Target_Omega = PID_Angle.Get_Out();

                PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
                PID_Omega.Set_Now(Rx_Data.Now_Omega);
                PID_Omega.TIM_Calculate_PeriodElapsedCallback();

                Target_Current = PID_Omega.Get_Out();

                PID_Current.Set_Target(Target_Current + Feedforward_Current);
                PID_Current.Set_Now(Rx_Data.Now_Current);
                PID_Current.TIM_Calculate_PeriodElapsedCallback();

                Target_Voltage = PID_Current.Get_Out();
            }
            else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                PID_Angle.Set_Target(Target_Angle);
                PID_Angle.Set_Now(Rx_Data.Now_Angle);
                PID_Angle.TIM_Calculate_PeriodElapsedCallback();

                Target_Omega = PID_Angle.Get_Out();

                PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
                PID_Omega.Set_Now(Rx_Data.Now_Omega);
                PID_Omega.TIM_Calculate_PeriodElapsedCallback();

                Target_Current = PID_Omega.Get_Out();
            }

            break;
        }
        default:
        {
            if (Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                Target_Voltage = 0.0f;
            }
            else if (Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                Target_Current = 0.0f;
            }

            break;
        }
        }
}

/**
 * @brief 功率控制算法, 修改电流目标值
 *
 */
void Motor_Dji_6020::Power_Limit_Control()
{
    // 若功率为正则考虑功率控制限制
    if (Power_Estimate > 0.0f)
    {
        if (Power_Factor >= 1.0f)
        {
            // 无需功率控制
        }
        else
        {
            // 需要功率控制

            // 根据功率估计公式解一元二次方程求电流值
            float a = Power_K_2;
            float b = Power_K_0 * Rx_Data.Now_Omega;
            float c = Power_A + Power_K_1 * Rx_Data.Now_Omega * Rx_Data.Now_Omega - Power_Factor * Power_Estimate;
            float delta, h;
            delta = b * b - 4 * a * c;
            if (delta < 0.0f)
            {
                // 无解
                Target_Current = 0.0f;
            }
            else
            {
                arm_sqrt_f32(delta, &h);
                float result_1, result_2;
                result_1 = (-b + h) / (2.0f * a);
                result_2 = (-b - h) / (2.0f * a);

                // 两个潜在的可行电流值, 取绝对值最小的那个
                if ((result_1 > 0.0f && result_2 < 0.0f) || (result_1 < 0.0f && result_2 > 0.0f))
                {
                    if ((Target_Current > 0.0f && result_1 > 0.0f) || (Target_Current < 0.0f && result_1 < 0.0f))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
                else
                {
                    if (Math_Abs(result_1) < Math_Abs(result_2))
                    {
                        Target_Current = result_1;
                    }
                    else
                    {
                        Target_Current = result_2;
                    }
                }
            }
        }
    }
}

/**
 * @brief 电机数据输出到CAN总线发送缓冲区
 *
 */
void Motor_Dji_6020::Output()
{
    Tx_Data[0] = (int16_t) Out >> 8;
    Tx_Data[1] = (int16_t) Out;
}
