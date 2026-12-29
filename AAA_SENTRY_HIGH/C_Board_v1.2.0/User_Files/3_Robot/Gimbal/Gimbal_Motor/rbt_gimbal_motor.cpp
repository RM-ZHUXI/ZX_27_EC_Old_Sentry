/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_gimbal_motor.cpp
  * @brief          : 云台电机封装实现。
  * @date           : 2026/4/18
  ******************************************************************************
  * @attention      :
  * 1. [双YAW改进 2026-07-31] 修改：YAW 6020 使用 CAN1，PITCH 一拖四继续使用 CAN2；
  * 2. YAW 走 CAN1 DJI 0x1FF 电流帧 [0:1]；
  * 3. PITCH 走一拖四 0x3FE 电流帧第 1 路，反馈按 0x301 解析。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "rbt_gimbal_motor.h"
#include "drv_math.h"
#include "../rbt_gimbal.h"  // PITCH 调参参数保留在 rbt_gimbal.h
#include <cmath>

namespace
{
static constexpr float DM_DRAGFOUR_CURRENT_RAW_MAX = 16384.0f;
static constexpr uint8_t CAN2_0X3FE_PITCH_L = 0;
static constexpr uint8_t CAN2_0X3FE_PITCH_H = 1;
/* [Small-yaw recovery sync 2026-08-01]
 * Centralized the yaw speed-filter units and coefficient so normal updates and
 * recovery synchronization cannot drift apart. */
static constexpr float YAW_OMEGA_FILTER_COEFFICIENT = 0.18f;
static constexpr float RADPS_TO_DPS = 57.29577951308232f;

static float Clamp_Float(const float value, const float min_value, const float max_value)
{
    if (!std::isfinite(value)) return 0.0f;
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static float Calc_Pitch_Current_Feedforward_Internal(float pitch_angle_deg)
{
    using namespace Gimbal_Tune;
    using namespace Gimbal_Fixed;

    // Candidate gravity model in the logged feedback-angle coordinates.
    // Shared by STA, PID fallback, startup and homing; old constant model removed.
    const float theta_rad = pitch_angle_deg * 0.01745329252f;
    float gravity = PITCH_GRAVITY_COS_RAW * std::cos(theta_rad)
                  + PITCH_GRAVITY_SIN_RAW * std::sin(theta_rad);
    gravity = Clamp_Float(gravity, PITCH_GRAVITY_MIN_RAW, PITCH_GRAVITY_MAX_RAW);

    const float ff = PITCH_CURRENT_FF_RAW + gravity;
    return Clamp_Float(ff, -PITCH_CURRENT_LIMIT_RAW, PITCH_CURRENT_LIMIT_RAW);
}

static float Move_Towards_Float(float current, float target, float max_delta)
{
    if (max_delta <= 0.0f) return target;
    const float delta = target - current;
    if (delta > max_delta) return current + max_delta;
    if (delta < -max_delta) return current - max_delta;
    return target;
}

}

void Class_Gimbal_Yaw_Motor::Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID can_rx_id)
{
    CAN_Handler = hcan;
    CAN_Rx_ID = can_rx_id;
    Motor.Init(hcan, can_rx_id, Motor_DJI_Control_Method_CURRENT, 6261);
    Filter_Omega_LowPass.Init(YAW_OMEGA_FILTER_COEFFICIENT, 0.0f);
    /* [Small-yaw feedback timeout 2026-08-01]
     * Start as never-received; control remains gated until a real 0x205 frame. */
    Last_Rx_Tick = 0U;
    /* [Small-YAW STA 2026-11-26] 未初始化 STA 前也保证斜率基准是安全的零。 */
    Last_Output_Raw = 0;
}

void Class_Gimbal_Yaw_Motor::CAN_RxCpltCallback(uint8_t *rx_data)
{
    Motor.CAN_RxCpltCallback(rx_data);
    /* [Small-yaw feedback timeout 2026-08-01]
     * Record frame arrival after the DJI parser accepts the routed 0x205 data. */
    Last_Rx_Tick = HAL_GetTick();
}

void Class_Gimbal_Yaw_Motor::TIM_100ms_Alive_PeriodElapsedCallback()
{
    Motor.TIM_100ms_Alive_PeriodElapsedCallback();
}

void Class_Gimbal_Yaw_Motor::TIM_Calculate_PeriodElapsedCallback()
{
    // 6020 底层反馈 Get_Now_Omega() 单位为 rad/s；
    // 上层 YAW 角度环输出按 deg/s 使用，因此这里滤波后的 Get_Filter_Omega() 统一改为 deg/s，
    // 避免原来“目标 deg/s、反馈 rpm”造成速度环单位不一致。
    Filter_Omega_LowPass.Set_Now(Get_Now_Omega() * RADPS_TO_DPS);
    Filter_Omega_LowPass.TIM_Calculate_PeriodElapsedCallback();
}

void Class_Gimbal_Yaw_Motor::Sync_Filter_Omega_To_Feedback()
{
    /* [Small-yaw recovery sync 2026-08-01]
     * Reinitialize both LPF input and output from the newest raw 6020 speed.
     * This is called only while current output is held at zero. */
    const float omega_dps = std::isfinite(Get_Now_Omega()) ?
                            (Get_Now_Omega() * RADPS_TO_DPS) : 0.0f;
    Filter_Omega_LowPass.Init(YAW_OMEGA_FILTER_COEFFICIENT, omega_dps);
}

/* [Small-YAW STA 2026-11-26]
 * 正常闭环复用 PITCH 的 Class_Linear_STA。YAW 没有重力前馈，feedforward 固定 0；
 * 目标微分前馈由 STA 内部 goal_rate 提供（Target_Yaw 本来就按 YAW_TARGET_STEP_MAX 斜坡推进），
 * 因此正常 STA 分支不要再叠加 Dual_Yaw_Target_Rate_Applied_Dps，否则斜坡期间会重复计入。
 * 这里返回的 output_current_raw 已经过 LinearSTAConfig 的 output_limit/output_slew，
 * 调用方不要再做第二次 Move_Towards 或电流低通。 */
void Class_Gimbal_Yaw_Motor::Init_Control(const LinearSTAConfig &config)
{
    (void)Linear_STA.Init(config); // 非法配置保持 STA 关闭，Calculate 返回 0
    Reset_Control();
}

void Class_Gimbal_Yaw_Motor::Reset_Control()
{
    Linear_STA.Reset(false); // 冷启动：z=0，不把启动/回收电流学成偏置
    Last_Output_Raw = 0;     // 复位后第一拍从零重新爬，不能继承旧斜率基准
}

Struct_Gimbal_Yaw_Control_Output Class_Gimbal_Yaw_Motor::Calculate_Control(
    float target_angle_deg, float feedback_angle_deg,
    float feedback_speed_dps, float dt_s)
{
    Struct_Gimbal_Yaw_Control_Output out;
    if (!Class_Linear_STA::Finite(target_angle_deg) ||
        !Class_Linear_STA::Finite(feedback_angle_deg) ||
        !Class_Linear_STA::Finite(feedback_speed_dps) ||
        !Class_Linear_STA::Finite(dt_s))
    {
        Linear_STA.Invalidate();
        Target_Current = 0.0f;
        return out;
    }

    const float output = Linear_STA.Calculate(target_angle_deg, feedback_angle_deg,
                                              feedback_speed_dps, 0.0f,
                                              static_cast<float>(Last_Output_Raw), dt_s);
    const LinearSTADebug &sta = Linear_STA.Get_Debug();
    out.target_omega_dps = sta.speed_target;
    out.target_current_raw = sta.correction + sta.compensation;
    out.output_current_raw = output;
    Target_Current = output;
    return out;
}

void Class_Gimbal_Yaw_Motor::Set_Target_Current(float target_current)
{
    Target_Current = target_current;
}

void Class_Gimbal_Yaw_Motor::Output()
{
    int16_t out = static_cast<int16_t>(Target_Current);
    if (out > 30000) out = 30000;
    if (out < -30000) out = -30000;

    uint8_t *tx_data = nullptr;
    if (CAN_Handler == &hcan1)
    {
        switch (CAN_Rx_ID)
        {
            case Motor_DJI_ID_0x205: tx_data = &CAN1_0x1ff_Tx_Data[0]; break;
            case Motor_DJI_ID_0x206: tx_data = &CAN1_0x1ff_Tx_Data[2]; break;
            case Motor_DJI_ID_0x207: tx_data = &CAN1_0x1ff_Tx_Data[4]; break;
            case Motor_DJI_ID_0x208: tx_data = &CAN1_0x1ff_Tx_Data[6]; break;
            default: break;
        }
    }
    else if (CAN_Handler == &hcan2)
    {
        switch (CAN_Rx_ID)
        {
            case Motor_DJI_ID_0x205: tx_data = &CAN2_0x1ff_Tx_Data[0]; break;
            case Motor_DJI_ID_0x206: tx_data = &CAN2_0x1ff_Tx_Data[2]; break;
            case Motor_DJI_ID_0x207: tx_data = &CAN2_0x1ff_Tx_Data[4]; break;
            case Motor_DJI_ID_0x208: tx_data = &CAN2_0x1ff_Tx_Data[6]; break;
            default: break;
        }
    }

    if (tx_data != nullptr)
    {
        /* [Small-YAW STA 2026-11-26] 只记录真正写入CAN缓存的值，作为下一拍斜率基准；
         * CAN邮箱是否接受不在这里判断，和 PITCH 的 Last_Output_Raw 语义一致。 */
        Last_Output_Raw = out;
        tx_data[0] = static_cast<uint8_t>(out >> 8);
        tx_data[1] = static_cast<uint8_t>(out & 0xFF);
    }
}

void Class_Gimbal_Pitch_Motor::Init(CAN_HandleTypeDef *hcan, uint16_t motor_id)
{
    CAN_Handler = hcan;
    Motor_Id = motor_id;
    Motor.Init(hcan, motor_id, 0);
    // [2026-09-15] 与设备初始化同步清除首帧/首输出诊断，不沿用上一次Init的数据。
    Feedback_Rx_Count = 0U;
    // [Pitch反馈观测 2026-10-11] 重初始化不得沿用上次接收的电流。
    Feedback_Current_Raw = 0;
    First_Feedback_Tick = First_Nonzero_Output_Tick = 0xFFFFFFFFU;
    Last_Output_Raw = 0;
    Target_Current = 0.0f;
    Enable_Flag = false;
    Data = {};
    Last_Pos_Deg = 0.0f;
    Init_Control(0.002f);
}


void Class_Gimbal_Pitch_Motor::Init_Control(float dt_s)
{
    using namespace Gimbal_Tune;
    using namespace Gimbal_Fixed;
    Control_Dt = (dt_s > 0.0001f) ? dt_s : 0.002f;

    /* 保留原串级 PID 供编译开关回退；默认正常闭环使用下方初始化的 Linear_STA。 */
    PID_Angle.Init(PITCH_ANGLE_KP, PITCH_ANGLE_KI, PITCH_ANGLE_KD,
                   0.0f, PITCH_ANGLE_I_MAX, PITCH_ANGLE_OUT_MAX,
                   Control_Dt, PITCH_ANGLE_DEADBAND, 0.0f, 0.0f,
                   PITCH_ANGLE_I_SEPARATE, PID_D_First_ENABLE);
    PID_Speed.Init(PITCH_SPEED_KP, PITCH_SPEED_KI, PITCH_SPEED_KD,
                   0.0f, PITCH_SPEED_I_MAX, PITCH_SPEED_OUT_MAX,
                   Control_Dt, PITCH_SPEED_DEADBAND, 0.0f, 0.0f,
                   0.0f, PID_D_First_DISABLE);
    LinearSTAConfig sta;
    sta.lambda = PITCH_STA_LAMBDA;
    sta.k1 = PITCH_STA_K1;
    sta.k2 = PITCH_STA_K2;
    sta.boundary = PITCH_STA_BOUNDARY_DPS;
    sta.target_rate_limit = PITCH_STA_TARGET_RATE_LIMIT_DPS;
    sta.compensation_limit = PITCH_STA_Z_MAX_RAW;
    sta.correction_limit = PITCH_STA_CORRECTION_MAX_RAW;
    sta.output_limit = PITCH_CURRENT_LIMIT_RAW;
    sta.output_slew = PITCH_CURRENT_SLEW_RAW_PER_S;
    Linear_STA.Init(sta); // Invalid config leaves STA disabled and Calculate returns zero.
    Current_Filter.Init(0.30f, 0.0f);
    Reset_Control();
}


void Class_Gimbal_Pitch_Motor::Reset_Control()
{
    Linear_STA.Reset(false); // Cold/fault/disabled entry must not learn the startup current as gravity.
    Control_Input_Speed = 0.0f;
    // [Pitch IMU速度反馈 2026-10-27] 移除旧差分/限速低通历史；复位后下一正常周期直接采用新的同源角速度。
    PID_Angle.Reset();
    PID_Speed.Reset();
    Last_Target_For_Vel = 0.0f;
    Last_Output_Current = 0.0f;
    Last_Feedback_Source = -1.0f;
    Cascade_Synced = false;
}


void Class_Gimbal_Pitch_Motor::Sync_Control(float target_angle_deg, float feedback_speed_dps, float feedback_source)
{
    // [Pitch IMU速度反馈 2026-10-27] 同步只复位控制历史，不建立速度滤波状态；下一正常周期使用当期测量。
    (void)feedback_speed_dps;
    Linear_STA.Reset((Linear_STA.Get_Debug().flags & LinearSTADebug::Active) != 0);
    Last_Target_For_Vel = target_angle_deg;
    Last_Output_Current = Calc_Pitch_Current_Feedforward_Internal(target_angle_deg);
    Last_Feedback_Source = feedback_source;
    Cascade_Synced = true;
    PID_Angle.Reset();
    PID_Speed.Reset();
}


Struct_Gimbal_Pitch_Control_Output Class_Gimbal_Pitch_Motor::Calculate_Home_Control(float target_angle_deg,
                                                                                     float feedback_angle_deg,
                                                                                     float feedback_speed_dps)
{
    Linear_STA.Reset(false); // Startup/home current is not a steady holding command.
    using namespace Gimbal_Fixed;
    Struct_Gimbal_Pitch_Control_Output out;
    if (!std::isfinite(target_angle_deg) || !std::isfinite(feedback_angle_deg) || !std::isfinite(feedback_speed_dps))
    {
        PID_Angle.Reset();
        PID_Speed.Reset();
        Last_Output_Current = 0.0f;
        Target_Current = 0.0f;
        out.output_current_raw = 0.0f;
        out.target_current_raw = 0.0f;
        out.target_omega_dps = 0.0f;
        out.gravity_current_raw = 0.0f;
        return out;
    }

    out.gravity_current_raw = Calc_Pitch_Current_Feedforward_Internal(feedback_angle_deg);
    float current = out.gravity_current_raw
                  + PITCH_HOME_PD_KP_RAW_PER_DEG * (target_angle_deg - feedback_angle_deg)
                  - PITCH_HOME_PD_KD_RAW_PER_DPS * feedback_speed_dps;
    current = Clamp_Float(current, -PITCH_HOME_CURRENT_LIMIT_RAW, PITCH_HOME_CURRENT_LIMIT_RAW);
    Current_Filter.Set_Now(current);
    Current_Filter.TIM_Calculate_PeriodElapsedCallback();
    out.output_current_raw = Current_Filter.Get_Out();
    out.target_current_raw = out.output_current_raw - out.gravity_current_raw;
    Last_Output_Current = out.output_current_raw;
    Target_Current = out.output_current_raw;
    return out;
}

Struct_Gimbal_Pitch_Control_Output Class_Gimbal_Pitch_Motor::Calculate_Startup_Control(float feedback_angle_deg,
                                                                                        float feedback_speed_dps)
{
    Linear_STA.Reset(false); // Startup/home current is not a steady holding command.
    using namespace Gimbal_Fixed;
    Struct_Gimbal_Pitch_Control_Output out;
    if (!std::isfinite(feedback_angle_deg) || !std::isfinite(feedback_speed_dps))
    {
        PID_Angle.Reset();
        PID_Speed.Reset();
        Last_Output_Current = 0.0f;
        Target_Current = 0.0f;
        out.output_current_raw = 0.0f;
        out.target_current_raw = 0.0f;
        out.target_omega_dps = 0.0f;
        out.gravity_current_raw = 0.0f;
        return out;
    }

    out.gravity_current_raw = Calc_Pitch_Current_Feedforward_Internal(feedback_angle_deg);
    float current = out.gravity_current_raw - PITCH_STARTUP_DAMPING_RAW_PER_DPS * feedback_speed_dps;
    current = Clamp_Float(current, -PITCH_STARTUP_CURRENT_LIMIT_RAW, PITCH_STARTUP_CURRENT_LIMIT_RAW);
    out.output_current_raw = current;
    out.target_current_raw = current - out.gravity_current_raw;
    Last_Output_Current = out.gravity_current_raw;
    Target_Current = current;
    return out;
}

Struct_Gimbal_Pitch_Control_Output Class_Gimbal_Pitch_Motor::Calculate_Cascade_Control(float target_angle_deg,
                                                                                        float feedback_angle_deg,
                                                                                        float feedback_speed_dps,
                                                                                        float feedback_source,
                                                                                        float dt_s)
{
    using namespace Gimbal_Tune;
    using namespace Gimbal_Fixed;
    ++Control_Sequence;
    Control_Input_Speed = feedback_speed_dps;
    if (PITCH_USE_LINEAR_STA)
    {
        if (!Cascade_Synced || feedback_source != Last_Feedback_Source)
            Linear_STA.Reset((Linear_STA.Get_Debug().flags & LinearSTADebug::Active) != 0);
        Last_Feedback_Source = feedback_source;
        Cascade_Synced = true;
        Struct_Gimbal_Pitch_Control_Output out;
        // Let the STA kernel reject invalid data before any clamping can mask it.
        // Its bitwise finite checks also work in optimized/fast-math builds.
        if (!Class_Linear_STA::Finite(target_angle_deg) || !Class_Linear_STA::Finite(feedback_angle_deg) ||
            !Class_Linear_STA::Finite(feedback_speed_dps) || !Class_Linear_STA::Finite(feedback_source) ||
            feedback_source < 0.0f || !Class_Linear_STA::Finite(dt_s))
        {
            Linear_STA.Invalidate();
            Last_Output_Current = Target_Current = 0.0f;
            return out;
        }
        // Use finite feedback directly: clipping speed can reverse the correction sign.
        out.gravity_current_raw = Calc_Pitch_Current_Feedforward_Internal(feedback_angle_deg);
        out.output_current_raw = Linear_STA.Calculate(target_angle_deg, feedback_angle_deg,
            feedback_speed_dps, out.gravity_current_raw, static_cast<float>(Last_Output_Raw), dt_s);
        const auto &sta = Linear_STA.Get_Debug();
        out.target_omega_dps = sta.speed_target;
        out.target_current_raw = sta.correction + sta.compensation;
        if (sta.flags & LinearSTADebug::Invalid) out.gravity_current_raw = 0.0f;
        Last_Output_Current = out.output_current_raw;
        Target_Current = out.output_current_raw;
        return out;
    }
    if (dt_s > 0.0001f && std::fabs(dt_s - Control_Dt) > 0.0001f)
    {
        Control_Dt = dt_s;
    }

    Struct_Gimbal_Pitch_Control_Output out;
    // [Pitch IMU速度反馈 2026-10-27] 新接入的速度也必须有限；异常时清零输出并完整复位，避免恢复时沿用旧状态。
    if (!std::isfinite(target_angle_deg) || !std::isfinite(feedback_angle_deg) ||
        !std::isfinite(feedback_speed_dps) || !std::isfinite(feedback_source))
    {
        Reset_Control();
        Target_Current = 0.0f;
        out.output_current_raw = 0.0f;
        out.target_current_raw = 0.0f;
        out.target_omega_dps = 0.0f;
        out.gravity_current_raw = 0.0f;
        return out;
    }

    out.gravity_current_raw = Calc_Pitch_Current_Feedforward_Internal(feedback_angle_deg);

    /* [Pitch IMU速度反馈 2026-10-27] 切换反馈源时复位PID并同步目标历史；速度每周期直接读取同源新测量。 */
    const bool source_changed = std::fabs(feedback_source - Last_Feedback_Source) > 0.5f;
    if ((!Cascade_Synced) || source_changed)
    {
        Last_Target_For_Vel = target_angle_deg;
        Last_Output_Current = out.gravity_current_raw;
        PID_Angle.Reset();
        PID_Speed.Reset();
        Cascade_Synced = true;
        Last_Feedback_Source = feedback_source;
    }

    /* ============ v33 标准串级 PID ============
     * 角度环: angle_error → target_omega
     * 速度环: (target_omega + FF) - measured_omega → target_current
     * 重力FF: feedback_angle → gravity_current
     * 输出:   target_current + gravity_current → motor
     */

    /* 外环：角度误差 → 目标角速度 */
    PID_Angle.Set_Target(target_angle_deg);
    PID_Angle.Set_Now(feedback_angle_deg);
    PID_Angle.TIM_Calculate_PeriodElapsedCallback();
    float target_omega = PID_Angle.Get_Out();
    out.target_omega_dps = target_omega;

    /* 目标角速度前馈：将目标角度变化率叠加到速度环输入端 */
    const float target_rate_raw = Clamp_Float((target_angle_deg - Last_Target_For_Vel) / Control_Dt,
                                              -PITCH_TARGET_RATE_LIMIT_DPS,
                                               PITCH_TARGET_RATE_LIMIT_DPS);
    Last_Target_For_Vel = target_angle_deg;

    /* [Pitch IMU速度反馈 2026-10-27] 正常内环采用上层同源角速度：当前BOARD_IMU为陀螺0.40低通+MEKF零偏校正。
     * 移除角度差分、2400变化率限制和0.12二次低通；反馈不做幅值截断，保留原噪声门限。
     * 角度PID、目标速度前馈、重力补偿、电流限幅/斜率限制均保持原计算。
     */
    float meas_for_speed_pid = feedback_speed_dps;
    if (Math_Abs(meas_for_speed_pid) < PITCH_SPEED_MEAS_NOISE_GATE_DPS)
    {
        meas_for_speed_pid = 0.0f;
    }

    const float speed_target = target_omega + PITCH_OMEGA_FF_GAIN * target_rate_raw;
    PID_Speed.Set_Target(speed_target);
    PID_Speed.Set_Now(meas_for_speed_pid);
    PID_Speed.TIM_Calculate_PeriodElapsedCallback();
    out.target_current_raw = PID_Speed.Get_Out();

    /* 最终输出：速度环电流 + 重力前馈 */
    const float current_cmd = Clamp_Float(out.target_current_raw + out.gravity_current_raw,
                                          -PITCH_CURRENT_LIMIT_RAW,
                                           PITCH_CURRENT_LIMIT_RAW);

    /* 输出斜率限制，防止电流指令跳变 */
    const float max_current_delta = PITCH_CURRENT_SLEW_RAW_PER_S * Control_Dt;
    const float raw_current = Move_Towards_Float(Last_Output_Current, current_cmd, max_current_delta);

    Last_Output_Current = raw_current;
    out.output_current_raw = raw_current;
    Target_Current = raw_current;
    return out;
}


float Class_Gimbal_Pitch_Motor::Get_Control_Speed_Target() const
{
    return Gimbal_Tune::PITCH_USE_LINEAR_STA ? Linear_STA.Get_Debug().speed_target : PID_Speed.Get_Target();
}

float Class_Gimbal_Pitch_Motor::Get_Control_Speed_Feedback() const
{
    return Gimbal_Tune::PITCH_USE_LINEAR_STA ? Linear_STA.Get_Debug().feedback_speed : PID_Speed.Get_Now();
}

void Class_Gimbal_Pitch_Motor::Enable()
{
    Enable_Flag = true;
}

void Class_Gimbal_Pitch_Motor::Disable()
{
    Enable_Flag = false;
    Reset_Control();
    Target_Current = 0.0f;
    Set_Zero_Output();
}

void Class_Gimbal_Pitch_Motor::Set_MIT_Limit(const Struct_DM_MIT_Limit &limit)
{
    Motor.Set_MIT_Limit(limit);
    (void)limit;
}

void Class_Gimbal_Pitch_Motor::Set_Target_Torque(float torq)
{
    Set_Target_Current(torq);
}

void Class_Gimbal_Pitch_Motor::Set_Target_Current(float current)
{
    /* 一拖四电流环：这里的 current 已经是原始电流指令 raw，不再按 A->raw 二次换算。 */
    Target_Current = current;
}

void Class_Gimbal_Pitch_Motor::Set_Target_MIT(float pos, float vel, float kp, float kd, float torq)
{
    (void)pos;
    (void)vel;
    (void)kp;
    (void)kd;
    Set_Target_Current(torq);
}

void Class_Gimbal_Pitch_Motor::Set_Zero_Output()
{
    Target_Current = 0.0f;
    Last_Output_Raw = 0;
    Linear_STA.Reset(false);
    if (CAN_Handler == &hcan2)
    {
        CAN2_0x3fe_Tx_Data[CAN2_0X3FE_PITCH_L] = 0;
        CAN2_0x3fe_Tx_Data[CAN2_0X3FE_PITCH_H] = 0;
    }
    else if (CAN_Handler == &hcan1)
    {
        CAN1_0x3fe_Tx_Data[CAN2_0X3FE_PITCH_L] = 0;
        CAN1_0x3fe_Tx_Data[CAN2_0X3FE_PITCH_H] = 0;
    }
}

void Class_Gimbal_Pitch_Motor::Output()
{
    const float current_cmd = Enable_Flag ? Clamp_Float(Target_Current, -DM_DRAGFOUR_CURRENT_RAW_MAX, DM_DRAGFOUR_CURRENT_RAW_MAX) : 0.0f;
    // [Pitch反装 2026-10-07] 电机反装后取消原发送端负号，使最终电流相对旧版整体取反；限幅、失能清零及控制坐标不变。
    const int16_t raw = static_cast<int16_t>(current_cmd);
    

    uint8_t *tx = nullptr;
    if (CAN_Handler == &hcan2)
    {
        tx = CAN2_0x3fe_Tx_Data;
    }
    else if (CAN_Handler == &hcan1)
    {
        tx = CAN1_0x3fe_Tx_Data;
    }

    if (tx != nullptr)
    {
        // [2026-09-15] 只在实际可写的CAN缓存上记录输出，不能宣称已经发送成功。
        Last_Output_Raw = raw;
        if (raw != 0 && First_Nonzero_Output_Tick == 0xFFFFFFFFU)
            First_Nonzero_Output_Tick = HAL_GetTick();
        tx[CAN2_0X3FE_PITCH_L] = static_cast<uint8_t>(raw & 0xFF);
        tx[CAN2_0X3FE_PITCH_H] = static_cast<uint8_t>((static_cast<uint16_t>(raw) >> 8) & 0xFF);
    }

    // [Pitch反馈观测 2026-10-11] 输出只更新Last_Output_Raw，禁止覆盖接收侧Data.Torq，避免把指令当成反馈。
}

void Class_Gimbal_Pitch_Motor::CAN_RxCpltCallback_CurrentLoop(uint8_t *rx_data, uint16_t len)
{
    if (rx_data == nullptr || len < 6U)
    {
        return;
    }

    const uint16_t pos_raw = static_cast<uint16_t>((static_cast<uint16_t>(rx_data[0]) << 8) | rx_data[1]);
    const int16_t vel_raw = static_cast<int16_t>((static_cast<uint16_t>(rx_data[2]) << 8) | rx_data[3]);
    const int16_t cur_raw = static_cast<int16_t>((static_cast<uint16_t>(rx_data[4]) << 8) | rx_data[5]);

    Data.Pos = static_cast<float>(pos_raw & 0x1FFFU) * 360.0f / 8192.0f;
    Data.Vel = static_cast<float>(vel_raw) * 0.06f;
    Data.Torq = static_cast<float>(cur_raw);
    // [Pitch反馈观测 2026-10-11] 独立保留真实反馈raw；Data.Torq仅为旧接口兼容，单位同样不是Nm。
    Feedback_Current_Raw = cur_raw;
    if (len >= 8U)
    {
        Data.T_Rotor = rx_data[6];
        Data.T_MOS = rx_data[7];
    }
    Data.Last_Rx_Tick = HAL_GetTick();
    // [2026-09-15] 只计入通过长度检查的真实反馈；首帧必须与控制侧启动门一致。
    if (Feedback_Rx_Count == 0U) First_Feedback_Tick = Data.Last_Rx_Tick;
    ++Feedback_Rx_Count;

    const float bias = Data.Pos - Last_Pos_Deg;
    Last_Pos_Deg = Data.Pos;
    if (bias > 180.0f) Data.Cycles--;
    if (bias < -180.0f) Data.Cycles++;
    Data.Angle_Total = static_cast<double>(Data.Pos) + 360.0 * Data.Cycles;
    Data.Err = 0U;
}
