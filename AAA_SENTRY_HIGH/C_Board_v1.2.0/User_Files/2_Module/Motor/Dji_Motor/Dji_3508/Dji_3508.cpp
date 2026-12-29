/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Dji_3508.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "Dji_3508.h"
#include <cstring>

/**
 * @brief 电机初始化
 */
void Motor_Dji_3508::Init(CAN_HandleTypeDef *hcan,
    Enum_Motor_DJI_ID can_Rx_ID, Enum_Motor_DJI_Control_Method motor_DJI_Control_Method,
    float gearbox_Rate, Enum_Motor_DJI_Power_Limit_Status power_Limit_Status,
    float current_Max)
{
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
    // [CN] 初始化时同步预期模式
    Expected_Motor_DJI_Control_Method = motor_DJI_Control_Method;

    Power_Limit_Status = power_Limit_Status;
    Gearbox_Rate = gearbox_Rate;
    Current_Max = current_Max;
    Tx_Data = allocate_tx_data(hcan, can_Rx_ID, Motor_DJI_GM6020_Driver_Version_DEFAULT);
}



/**
 * @brief CAN通信接收回调函数
 *
 * @param Rx_Data 接收的数据
 */
void Motor_Dji_3508::CAN_RxCpltCallback(uint8_t *Rx_Data)
{
    // 回调入口使用当前帧数据，避免 CAN1 多电机反馈连续进入时解析到上一帧/下一帧。
    if ((CAN_Manage_Object != nullptr) && (Rx_Data != nullptr))
    {
        std::memcpy(CAN_Manage_Object->Rx_Buffer.Data, Rx_Data, 8);
    }

    // 滑动窗口, 判断电机是否在线
    Flag += 1;

    Data_Process();
}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 */
void Motor_Dji_3508::TIM_100ms_Alive_PeriodElapsedCallback()
{
    // --- 1. 掉线检测 ---
    if (Flag == Pre_Flag)
    {
        if (Motor_DJI_Status == Motor_DJI_Status_ENABLE) {
            Motor_DJI_Status = Motor_DJI_Status_DISABLE;
            // 掉线切到电流模式并清零
            Motor_DJI_Control_Method = Motor_DJI_Control_Method_CURRENT;
            Target_Current = 0.0f;

            // PID 清空内部状态
            PID_Angle.Reset();
            PID_Omega.Reset();
        }
    }
    // --- 2. 重连检测 ---
    else
    {
        if (Motor_DJI_Status == Motor_DJI_Status_DISABLE)
        {
            // 恢复掉线前的控制模式
            Motor_DJI_Control_Method = Expected_Motor_DJI_Control_Method;

            // [CN] 软启动：同步目标值，防止重连瞬间的机械冲击
            if (Motor_DJI_Control_Method == Motor_DJI_Control_Method_OMEGA) {
                Target_Omega = Rx_Data.Now_Omega;
            }
            else if (Motor_DJI_Control_Method == Motor_DJI_Control_Method_ANGLE) {
                Target_Angle = Rx_Data.Now_Angle;
            }

            PID_Angle.Reset();
            PID_Omega.Reset();
            Motor_DJI_Status = Motor_DJI_Status_ENABLE;
        }
    }
    Pre_Flag = Flag;
}


/**
 * @brief TIM定时器中断计算回调函数
 */
void Motor_Dji_3508::TIM_Calculate_PeriodElapsedCallback()
{
    // [CN] 安全保护：掉线则跳过所有计算，不更新 Out，不写入发送缓冲区
    if (Motor_DJI_Status == Motor_DJI_Status_DISABLE) return;

    PID_Calculate();

    float tmp_value = Target_Current + Feedforward_Current;
    Math_Constrain(&tmp_value, -Current_Max, Current_Max);
    Out = tmp_value * Current_To_Out;

    Power_Estimate = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Target_Current, Rx_Data.Now_Omega * Gearbox_Rate);

    Output();

    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE)
    {
        Feedforward_Current = 0.0f;
        Feedforward_Omega = 0.0f;
    }
}




/**
 * @brief TIM定时器中断功率控制善后计算回调函数, 计算周期取决于电机反馈周期
 *
 */
void Motor_Dji_3508::TIM_Power_Limit_After_Calculate_PeriodElapsedCallback()
{
    if (Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE)
    {
        Power_Limit_Control();
    }

    Math_Constrain(&Target_Current, -Current_Max, Current_Max);
    Out = Target_Current * Current_To_Out;

    Output();

    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}

/**
 * @brief 数据处理过程
 *
 */
void Motor_Dji_3508::Data_Process()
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
    Rx_Data.Total_Encoder = Rx_Data.Total_Round * Encoder_Num_Per_Round + tmp_encoder;

    // 计算电机本身信息
    Rx_Data.Now_Angle = (float) Rx_Data.Total_Encoder / (float) Encoder_Num_Per_Round * 2.0f * PI / Gearbox_Rate;
    Rx_Data.Now_Omega = (float) tmp_omega * RPM_TO_RADPS / Gearbox_Rate;
    Rx_Data.Now_Current = float(tmp_current) / Current_To_Out;
    Rx_Data.Now_Temperature = tmp_buffer->Temperature + CELSIUS_TO_KELVIN;
    Rx_Data.Now_Power = power_calculate(Power_K_0, Power_K_1, Power_K_2, Power_A, Rx_Data.Now_Current, Rx_Data.Now_Omega * Gearbox_Rate);

    // 存储预备信息
    Rx_Data.Pre_Encoder = tmp_encoder;
}

/**
 * @brief 计算PID
 *
 */
void Motor_Dji_3508::PID_Calculate()
{
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_CURRENT):
    {
        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Rx_Data.Now_Omega);
        PID_Omega.TIM_Calculate_PeriodElapsedCallback();

        Target_Current = PID_Omega.Get_Out();

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        PID_Angle.Set_Target(Target_Angle);
        PID_Angle.Set_Now(Rx_Data.Now_Angle);
        PID_Angle.TIM_Calculate_PeriodElapsedCallback();

        Target_Omega = PID_Angle.Get_Out();

        PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
        PID_Omega.Set_Now(Rx_Data.Now_Omega);
        PID_Omega.TIM_Calculate_PeriodElapsedCallback();

        Target_Current = PID_Omega.Get_Out();

        break;
    }
    default:
    {
        Target_Current = 0.0f;

        break;
    }
    }
}

/**
 * @brief 功率控制算法, 修正目标电流值
 * @note 该函数应在仲裁层分配完 Power_Factor 后调用
 */
void Motor_Dji_3508::Power_Limit_Control()
{
    // 只有当预测功耗为正（耗电状态）且仲裁因子生效（预算不足）时，才执行限幅
    if (Power_Estimate > 0.0f && Power_Factor < 1.0f)
    {
        // 1. 计算当前转子角速度 (rad/s)
        float rotor_omega = Rx_Data.Now_Omega * Gearbox_Rate;

        // 2. 计算本电机被分配到的功率额度 (瓦特)
        float p_limit = Power_Factor * Power_Estimate;

        // 3. 构造一元二次方程系数: a*I^2 + b*I + c = 0
        // 其中 I 是我们要反求的电流限制边界
        float a = Power_K_2;                                     // 铜损系数
        float b = Power_K_0 * rotor_omega;                       // 机械做功系数
        float c = Power_K_1 * rotor_omega * rotor_omega + Power_A - p_limit; // 阻尼损耗 + 静态功耗 - 预算

        // 4. 计算判别式 delta = b^2 - 4ac
        float delta = b * b - 4.0f * a * c;

        if (delta < 0.0f)
        {
            // 如果无解，说明即使电流为 0，静态和转动损耗也已经超过了分配额度
            Target_Current = 0.0f;
        }
        else
        {
            // 5. 求解两个可能的电流值
            float h;
            arm_sqrt_f32(delta, &h); // 使用 CMSIS-DSP 库提供的快速开方

            float result_1 = (-b + h) / (2.0f * a);
            float result_2 = (-b - h) / (2.0f * a);

            // 6. 择优选根
            // 我们选择绝对值较小的根。原因有二：
            // (1) 绝对值小的电流产生的铜损(I^2*R)最小，效率最高。
            // (2) 另一个根通常对应电机堵转或反向运行的极端不稳定解。
            if (fabsf(result_1) < fabsf(result_2))
            {
                Target_Current = result_1;
            }
            else
            {
                Target_Current = result_2;
            }
        }
    }
    // 提示：如果 Power_Estimate < 0，代表电机在发电，
    // 发电状态不消耗功率配额，Target_Current 保持 PID 输出不变即可。
}

/**
 * @brief 电机数据输出到CAN总线发送缓冲区
 *
 */
void Motor_Dji_3508::Output()
{
    Tx_Data[0] = static_cast<int16_t>(Out) >> 8;
    Tx_Data[1] = static_cast<int16_t>(Out);
}