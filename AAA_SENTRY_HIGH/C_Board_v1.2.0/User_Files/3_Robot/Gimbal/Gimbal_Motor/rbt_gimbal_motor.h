/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_gimbal_motor.h
  * @brief          : 云台电机封装声明。
  * @date           : 2026/4/18
  ******************************************************************************
  * @attention      :
  * 1. YAW 轴继续使用 DJI 6020 的 0x1FF 电流控制；
  * 2. PITCH 轴为“一拖四”电流环控制，不是 MIT 力矩控制；
  * 3. Set_Target_Current() 的单位为原始电流 raw，范围 ±16384；
  * 4. PITCH 当前通过 CAN2 的 0x3FE 第 1 路下发电流，并按 0x301 反馈解析。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef RBT_GIMBAL_MOTOR_H
#define RBT_GIMBAL_MOTOR_H

#include "Dji_6020.h"
#include "DM_4310.h"
#include "alg_filter.h"
#include "alg_PID.h"
#include "alg_linear_sta.h"
#include "drv_can.h"

struct Struct_Gimbal_Pitch_Control_Output
{
    float target_omega_dps = 0.0f;
    float target_current_raw = 0.0f;
    float gravity_current_raw = 0.0f;
    float output_current_raw = 0.0f;
};

/* [Small-YAW STA 2026-11-26] 正常闭环输出；限位回收/回退仍用 P-P，不经过此结构。 */
struct Struct_Gimbal_Yaw_Control_Output
{
    float target_omega_dps = 0.0f;
    float target_current_raw = 0.0f;
    float output_current_raw = 0.0f;
};

class Class_Gimbal_Yaw_Motor
{
public:
    Motor_Dji_6020 Motor;
    Class_Filter_LowPass Filter_Omega_LowPass;

    void Init(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID can_rx_id);
    void CAN_RxCpltCallback(uint8_t *rx_data);
    void TIM_100ms_Alive_PeriodElapsedCallback();
    void TIM_Calculate_PeriodElapsedCallback();
    /* [Small-yaw recovery sync 2026-08-01]
     * Added an explicit speed-filter synchronization for first feedback and
     * offline recovery so stale omega cannot create a second-cycle current kick. */
    void Sync_Filter_Omega_To_Feedback();
    /* [Small-YAW STA 2026-11-26] 正常闭环线性滑模/STA；回收与编译回退继续走上面的 P-P。
     * Calculate_Control 内部已完成 output_limit / output_slew，不要再在外面叠 Move_Towards。 */
    void Init_Control(const LinearSTAConfig &config);
    void Reset_Control();
    Struct_Gimbal_Yaw_Control_Output Calculate_Control(float target_angle_deg,
                                                       float feedback_angle_deg,
                                                       float feedback_speed_dps,
                                                       float dt_s);
    const LinearSTADebug &Get_STA_Debug() const { return Linear_STA.Get_Debug(); }
    void Set_Target_Current(float target_current);
    void Output();

    inline float Get_Now_Omega() const { return Motor.Get_Now_Omega(); }
    inline float Get_Now_Omega_RPM() const { return Motor.Get_Now_Omega() * 9.5492966f; }
    inline float Get_Now_Angle() const { return Motor.Get_Now_Angle(); }
    inline float Get_Now_Angle_Deg() const { return Motor.Get_Now_Angle() * 57.2957795f; }
    /* [Small-YAW STA 2026-11-26] 原有 YAW6020 细项遥测组会读这两个量；包装类之前没转发，
     * 导致 USER_TASK_DEBUG_SHOW_YAW_6020=1 时无法编译。 */
    inline float Get_Now_Current() const { return Motor.Get_Now_Current(); }
    inline float Get_Now_Temperature() const { return Motor.Get_Now_Temperature(); }
    inline float Get_Filter_Omega() const { return Filter_Omega_LowPass.Get_Out(); }
    inline Enum_Motor_DJI_Status Get_Status() const { return Motor.Get_Status(); }
    /* [Small-yaw feedback timeout 2026-08-01]
     * Added a frame-level timestamp so the gimbal can stop earlier than the
     * legacy 100 ms alive-state update when 0x205 feedback disappears. */
    inline uint32_t Get_Last_Rx_Tick() const { return Last_Rx_Tick; }

private:
    CAN_HandleTypeDef *CAN_Handler = nullptr;
    Enum_Motor_DJI_ID CAN_Rx_ID = Motor_DJI_ID_0x205;
    float Target_Current = 0.0f;
    /* [Small-yaw feedback timeout 2026-08-01]
     * Updated only by a valid routed 0x205 callback; zero means no frame yet. */
    volatile uint32_t Last_Rx_Tick = 0U;
    /* [Small-YAW STA 2026-11-26] 与 PITCH 一样用最后写入 CAN 缓存的 raw 作斜率基准；
     * 不能拿目标电流或上一周期 PID 输出代替，否则门控清零后第一拍会从旧值爬。 */
    Class_Linear_STA Linear_STA;
    int16_t Last_Output_Raw = 0;
};

class Class_Gimbal_Pitch_Motor
{
public:
    Class_DM_4310 Motor;

    void Init(CAN_HandleTypeDef *hcan, uint16_t motor_id);
    void Enable();
    void Disable();
    void Set_MIT_Limit(const Struct_DM_MIT_Limit &limit);
    void Set_Target_Torque(float torq);       /* 兼容旧接口：torq 实际按 raw 电流处理 */
    void Set_Target_Current(float current);    /* 一拖四 raw 电流，±16384 */
    void Set_Target_MIT(float pos, float vel, float kp, float kd, float torq);
    void Set_Zero_Output();
    void Output();
    void CAN_RxCpltCallback_CurrentLoop(uint8_t *rx_data, uint16_t len = 8);

    /* [Pitch IMU速度反馈 2026-10-27] 电机模块负责可选线性STA/PID、速度幅值保护、重力前馈及电流限幅/斜率限制。
     * feedback_speed_dps由上层提供同源角速度；当前BOARD_IMU已低通并校正零偏，不再在此差分/二次滤波。
     * 调参参数仍保留在 rbt_gimbal.h，便于云台调试。
     */
    void Init_Control(float dt_s);
    void Reset_Control();
    void Sync_Control(float target_angle_deg, float feedback_speed_dps, float feedback_source);
    Struct_Gimbal_Pitch_Control_Output Calculate_Cascade_Control(float target_angle_deg,
                                                                 float feedback_angle_deg,
                                                                 float feedback_speed_dps,
                                                                 float feedback_source,
                                                                 float dt_s);
    Struct_Gimbal_Pitch_Control_Output Calculate_Home_Control(float target_angle_deg,
                                                              float feedback_angle_deg,
                                                              float feedback_speed_dps);
    Struct_Gimbal_Pitch_Control_Output Calculate_Startup_Control(float feedback_angle_deg,
                                                                 float feedback_speed_dps);
    const LinearSTADebug &Get_STA_Debug() const { return Linear_STA.Get_Debug(); }
    float Get_Control_Speed_Target() const;
    float Get_Control_Speed_Feedback() const;
    float Get_Control_Input_Speed() const { return Control_Input_Speed; }
    uint32_t Get_Control_Sequence() const { return Control_Sequence; }
    inline Class_PID &Get_Angle_PID() { return PID_Angle; }
    inline Class_PID &Get_Speed_PID() { return PID_Speed; }

    inline const Struct_DM_Motor_Data &Get_Data() const { return Data; }
    inline float Get_Encoder_Pos_Deg() const { return Data.Pos; }
    inline float Get_Encoder_Total_Angle_Deg() const { return static_cast<float>(Data.Angle_Total); }
    inline float Get_Encoder_Vel_Dps() const { return Data.Vel; }
    inline uint8_t Get_Err() const { return Data.Err; }
    inline uint8_t Get_T_MOS() const { return Data.T_MOS; }
    inline uint8_t Get_T_Rotor() const { return Data.T_Rotor; }
    inline uint32_t Get_Last_Rx_Tick() const { return Data.Last_Rx_Tick; }
    inline bool Get_Enable_Flag() const { return Enable_Flag; }

    // [Pitch启动链诊断 2026-09-15] 帧计数与首帧时刻来自有效0x301回调；输出时刻仅表示已写CAN缓存，不等于硬件执行。
    volatile uint32_t Feedback_Rx_Count = 0U;
    // [Pitch反馈观测 2026-10-11] 仅由0x301接收更新；一拖四D4/D5有符号电流raw，不是MIT的12位扭矩/Nm。
    volatile int16_t Feedback_Current_Raw = 0;
    volatile uint32_t First_Feedback_Tick = 0xFFFFFFFFU; // 系统ms，尚未收到时为全F。
    uint32_t First_Nonzero_Output_Tick = 0xFFFFFFFFU; // 首次非零0x3FE缓存，系统ms。
    volatile int16_t Last_Output_Raw = 0; // [2026-10-11] 中断输出、主循环观测；最终CAN缓存电流raw，不代表实测电流。

private:
    CAN_HandleTypeDef *CAN_Handler = nullptr;
    uint16_t Motor_Id = 1U;
    float Target_Current = 0.0f;
    bool Enable_Flag = false;
    Struct_DM_Motor_Data Data = {};
    float Last_Pos_Deg = 0.0f;

    Class_Linear_STA Linear_STA;
    float Control_Input_Speed = 0.0f;
    uint32_t Control_Sequence = 0;
    Class_PID PID_Angle;
    Class_PID PID_Speed;
    Class_Filter_LowPass Speed_Filter;
    Class_Filter_LowPass Current_Filter;
    float Control_Dt = 0.002f;
    float Last_Target_For_Vel = 0.0f;
    // [Pitch IMU速度反馈 2026-10-27] 删除旧角度差分与速度低通状态，控制直接使用当期角速度测量。
    float Last_Output_Current = 0.0f;
    float Last_Feedback_Source = -1.0f;
    bool Cascade_Synced = false;

};

#endif // C_BOARD_RBT_GIMBAL_MOTOR_H
