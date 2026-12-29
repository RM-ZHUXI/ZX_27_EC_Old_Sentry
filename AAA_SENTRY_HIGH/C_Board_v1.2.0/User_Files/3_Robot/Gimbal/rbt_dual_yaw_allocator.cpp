/* [双YAW大YAW低速闭环阶段 2026-08-02]
 * 修改：执行统一坐标关系“枪口世界角=大YAW世界角+小YAW相对角”，并通过0x313/0x315握手接通大YAW。
 * 未确认下板安全状态时只发送当前反馈HOLD，禁止目标跨坐标epoch或带着历史误差突然动作。 */
#include "rbt_dual_yaw_allocator.h"
#include "rbt_cruise_motion.h"
#include "task_config.h"

#include <cmath>

namespace
{
/* [双YAW内部常量中文说明 2026-08-02]
 * 修改：逐项标明调度周期和内部模式值，避免把预览模式误认为电机授权。 */
constexpr float DUAL_YAW_DT_S = 0.002f;                    // 分配器固定调度周期，单位s（2ms）。
constexpr uint8_t DUAL_YAW_PREVIEW_MODE_RELATIVE_HOLD = 4U;
static_assert(USER_TASK_CHASSIS_FOLLOW_TURN_DPS > 0.0f && USER_TASK_CHASSIS_FOLLOW_TURN_DPS <= 371.0f,
              "Turn rate must fit the lower board command range");
static_assert(USER_TASK_CHASSIS_FOLLOW_RETURN_DPS > 0.0f, "Return rate must be positive");
constexpr uint8_t DUAL_YAW_PREVIEW_MODE_DISABLED = 0U;    // 输入无效/待机，仅复位和等待同步。
constexpr uint8_t DUAL_YAW_PREVIEW_MODE_HOLD = 1U;        // 大YAW目标锁存，小YAW优先承担枪口变化。
constexpr uint8_t DUAL_YAW_PREVIEW_MODE_CRUISE = 3U;      // 下板以执行底盘指令的反向半速巡航。
constexpr uint8_t DUAL_YAW_PREVIEW_MODE_FOLLOW = 2U;      // 大YAW参与跟随，把小YAW拉回中间工作区。
constexpr uint8_t DUAL_YAW_SMALL_CONTROL_DISABLED = 0U;   // 小YAW接管宏关闭。
constexpr uint8_t DUAL_YAW_SMALL_CONTROL_BLOCKED = 1U;    // 坐标/反馈/恢复条件阻断。
constexpr uint8_t DUAL_YAW_SMALL_CONTROL_SYNCING = 2U;    // 等待Gimbal完成零电流同步并确认序号。
constexpr uint8_t DUAL_YAW_SMALL_CONTROL_ACTIVE = 3U;     // Gimbal已实际应用统一小YAW目标。

static_assert((USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN == 1.0f) ||
              (USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN == -1.0f),
              "External big-yaw IMU sign must be +1 or -1");
static_assert(USER_TASK_DUAL_YAW_FOLLOW_START_DEG > USER_TASK_DUAL_YAW_FOLLOW_RETAIN_DEG +
              USER_TASK_DUAL_YAW_FOLLOW_EXIT_REQUIRED_BAND_DEG,
              "Follow start must be outside the completion window");
static_assert(USER_TASK_DUAL_YAW_BIG_IMU_JUMP_LIMIT_DEG > 0.0f,
              "Dual-yaw IMU jump limit must be positive");
static_assert(USER_TASK_DUAL_YAW_FOLLOW_RETAIN_DEG > USER_TASK_DUAL_YAW_FOLLOW_EXIT_FEEDBACK_BAND_DEG &&
              USER_TASK_DUAL_YAW_FOLLOW_EXIT_FEEDBACK_BAND_DEG >= USER_TASK_DUAL_YAW_FOLLOW_EXIT_REQUIRED_BAND_DEG &&
              USER_TASK_DUAL_YAW_FOLLOW_EXIT_REQUIRED_BAND_DEG > 0.0f,
              "Completion windows must be positive and on the retained side");
static_assert(USER_TASK_DUAL_YAW_BIG_FULL_RATE_OFFSET_DEG > USER_TASK_DUAL_YAW_FOLLOW_START_DEG,
              "Full-rate offset must be above the follow-start node");
static_assert(USER_TASK_DUAL_YAW_BIG_TARGET_RATE_LIMIT_DPS > 0.0f &&
              USER_TASK_DUAL_YAW_BIG_ACCEL_LIMIT_DPS2 > 0.0f &&
              USER_TASK_DUAL_YAW_BIG_DECEL_LIMIT_DPS2 > 0.0f,
              "Profile limits must be positive");
static_assert(USER_TASK_DUAL_YAW_BIG_START_RATE_DPS >= 0.0f &&
              USER_TASK_DUAL_YAW_BIG_START_RATE_DPS <= USER_TASK_DUAL_YAW_BIG_TARGET_RATE_LIMIT_DPS,
              "Startup speed must fit the trajectory speed limit");
static_assert(USER_TASK_DUAL_YAW_FOLLOW_EXIT_STABLE_CYCLES > 0U &&
              USER_TASK_DUAL_YAW_FOLLOW_EXIT_STABLE_CYCLES <= 65535U,
              "Profile settle count must fit uint16_t");
}

float Class_Dual_Yaw_Allocator::Clamp_Float(float value,
                                            float min_value,
                                            float max_value) const
{
    if (!Yaw_Trapezoid::Finite(value)) return 0.0f;
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

float Class_Dual_Yaw_Allocator::Apply_Deadband(float value, float deadband) const
{
    value = Clamp_Float(value, -1.0f, 1.0f);
    if (value > deadband) return (value - deadband) / (1.0f - deadband);
    if (value < -deadband) return (value + deadband) / (1.0f - deadband);
    return 0.0f;
}

double Class_Dual_Yaw_Allocator::Move_Towards(double current,
                                               double target,
                                               double step) const
{
    if (target > current + step) return current + step;
    if (target < current - step) return current - step;
    return target;
}

void Class_Dual_Yaw_Allocator::Reset_Profile(double position)
{
    Big_Yaw_Profile_State.position = position;
    Big_Yaw_Profile_State.velocity = 0.0;
    Big_Yaw_Profile_Goal_Total_Deg = position;
    Big_Yaw_Profile_Goal_Rate_Dps = 0.0f;
    Big_Yaw_Profile_Acceleration_Dps2 = 0.0f;
    Small_Yaw_Relative_Feedforward_Dps = 0.0f;
    if (!Follow_Active) Follow_Direction = 0;
    Follow_Stop_Stable_Cycles = 0U;
    Follow_Braking = false;
    Follow_Exit_Reason = 0U;
    Big_Yaw_Profile_Fault = false;
}

float Class_Dual_Yaw_Allocator::Follow_Desired_Rate(float offset) const
{
    const float retain = USER_TASK_DUAL_YAW_FOLLOW_RETAIN_DEG;
    const float start = USER_TASK_DUAL_YAW_FOLLOW_START_DEG;
    const float full = USER_TASK_DUAL_YAW_BIG_FULL_RATE_OFFSET_DEG;
    const float start_rate = USER_TASK_DUAL_YAW_BIG_START_RATE_DPS;
    const float max_rate = USER_TASK_DUAL_YAW_BIG_TARGET_RATE_LIMIT_DPS;
    if (offset <= retain) return 0.0f;
    if (offset <= start) return start_rate * (offset - retain) / (start - retain);
    if (offset >= full) return max_rate;
    return start_rate + (max_rate - start_rate) * (offset - start) / (full - start);
}

void Class_Dual_Yaw_Allocator::Finish_Follow(uint8_t reason)
{
    Follow_Active = false;
    Follow_Braking = std::fabs(Big_Yaw_Profile_State.velocity) > 0.0;
    Follow_Direction = 0;
    Follow_Stop_Stable_Cycles = 0U;
    Follow_Entry_Source = Dual_Yaw_Follow_Entry_None;
    Follow_Exit_Reason = reason;
    ++Follow_Exit_Count;
}

void Class_Dual_Yaw_Allocator::Init(float small_target_min_deg,
                                    float small_target_max_deg)
{
    /* [双YAW配置范围保护 2026-08-02]
     * 修复：若小YAW目标上下限颠倒，则在分配器入口拒绝该配置，禁止错误范围进入状态机。 */
    if (Yaw_Trapezoid::Finite(small_target_min_deg) &&
        Yaw_Trapezoid::Finite(small_target_max_deg) &&
        (small_target_min_deg < small_target_max_deg))
    {
        Small_Yaw_Target_Min_Deg = small_target_min_deg;
        Small_Yaw_Target_Max_Deg = small_target_max_deg;
    }

    Startup_Small_Yaw_Valid = false;
    Startup_Small_Yaw_Deg = 0.0f;
    Chassis_Follow_Active = false;
    Chassis_Turn_Dps = 0.0f;
    Feedback_Ready = false;
    Coordinate_Valid = false;
    Synchronized = false;
    Follow_Active = false;
    Small_Yaw_Target_Saturated = false;
    Small_Target_Control_Ready = false;
    Small_Target_Override_Requested = false;
    Small_Target_Override_Armed = false;
    Big_Yaw_Command_Path_Ready = false;
    Big_Yaw_Command_Request_Allowed = false;
    Big_Yaw_Command_Ready = false;
    Target_Anti_Windup_Active = false;
    Big_Yaw_Follow_Output_Active = false;
    Big_Yaw_Feedback_Jump_Fault = false;
    Block_Reason = Dual_Yaw_Block_Standby;
    Small_Target_Control_State = DUAL_YAW_SMALL_CONTROL_BLOCKED;
    Small_Target_Override_Block_Reason = Dual_Yaw_Block_Standby;
    Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Output_Disabled;
    Command_Preview_Mode = DUAL_YAW_PREVIEW_MODE_DISABLED;
    Command_Tx_Mode = DUAL_YAW_PREVIEW_MODE_DISABLED;
    Big_Yaw_Command_Handshake_State = 0U;
    Follow_Entry_Source = Dual_Yaw_Follow_Entry_None;
    Big_Yaw_Coordinate_Epoch = 0U;
    Lower_Command_Ack_Lag = 0xFFU;
    Synchronize_Count = 0U;
    Small_Target_Takeover_Count = 0U;
    Small_Target_Rebase_Count = 0U;
    Target_Anti_Windup_Count = 0U;
    Big_Yaw_Feedback_Jump_Count = 0U;
    Follow_Enter_Count = 0U;
    Follow_Exit_Count = 0U;
    Big_Yaw_Last_Sample_Valid = false;
    Big_Yaw_Last_Raw_Total_Deg = 0.0;
    Small_Target_Override_Armed_Last = false;
    Target_Anti_Windup_Active_Last = false;
    Recovery_Hold_Active = false; // [2026-09-15] Init时清除恢复锁存，与本次世界坐标重新建立。
    Recovery_Hold_Target_Deg = 0.0;
    Cruise_State = Dual_Yaw_Cruise_OFF;
    Cruise_Gun_Hold_Deg = 0.0;
    Cruise_Small_Yaw_Sweep_Deg = 0.0f;
    Cruise_Small_Yaw_Direction = 1;
    Cruise_Small_Yaw_Sweep_Rate_Dps = 0.0f;
    Cruise_Small_Yaw_World_Rate_Limited = false;
    Gun_Yaw_Target_Applied_Rate_Dps = 0.0f;
    Follow_Required_Metric_Deg = 0.0f;
    Follow_Feedback_Metric_Deg = 0.0f;
    Reset_Profile(0.0);
}

void Class_Dual_Yaw_Allocator::Reset_To_Current_Feedback()
{
    Chassis_Follow_Active = false;
    Chassis_Turn_Dps = 0.0f;
    Cruise_State = Dual_Yaw_Cruise_OFF;
    // [2026-11-26] 待机/故障复位同时清掉巡航摆动状态，避免下次进入继承旧的幅值与方向。
    Cruise_Small_Yaw_Sweep_Deg = 0.0f;
    Cruise_Small_Yaw_Direction = 1;
    Cruise_Small_Yaw_Sweep_Rate_Dps = 0.0f;
    Cruise_Small_Yaw_World_Rate_Limited = false;
    /* [双YAW无扰复位 2026-08-02]
     * 新增：待机或反馈无效期间不积累隐藏枪口目标；恢复后的首个有效周期从实测枪口方向和当前大YAW角重新同步。 */
    Synchronized = false;
    Follow_Active = false;
    Command_Preview_Mode = DUAL_YAW_PREVIEW_MODE_DISABLED;
    Command_Tx_Mode = DUAL_YAW_PREVIEW_MODE_DISABLED;
    Big_Yaw_Command_Handshake_State = 0U;
    Follow_Entry_Source = Dual_Yaw_Follow_Entry_None;
    Gun_Yaw_Target_Rate_Dps = 0.0f;
    Gun_Yaw_Target_Applied_Rate_Dps = 0.0f;
    Big_Yaw_Target_Rate_Dps = 0.0f;
    Big_Yaw_Command_Tx_Rate_Dps = 0.0f;
    Big_Yaw_Follow_Output_Active = false;
    Target_Anti_Windup_Active = false;
    Target_Anti_Windup_Active_Last = false;

    if (Coordinate_Valid)
    {
        Gun_Yaw_Target_Total_Deg = Gun_Yaw_Feedback_Total_Deg;
        Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Big_Yaw_Command_Tx_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Small_Yaw_Required_Deg = Small_Yaw_Feedback_Deg;
        Small_Yaw_Target_Deg = Clamp_Float(Small_Yaw_Feedback_Deg,
                                           Small_Yaw_Target_Min_Deg,
                                           Small_Yaw_Target_Max_Deg);
    }
    else
    {
        Gun_Yaw_Target_Total_Deg = 0.0;
        Big_Yaw_Target_Total_Deg = 0.0;
        Big_Yaw_Command_Tx_Target_Total_Deg = 0.0;
        Small_Yaw_Required_Deg = 0.0;
        Small_Yaw_Target_Deg = 0.0f;
    }

    Gun_Yaw_Target_Error_Deg = 0.0;
    Reset_Profile(Big_Yaw_Target_Total_Deg);
    Big_Yaw_Target_Error_Deg = Big_Yaw_Target_Total_Deg - Big_Yaw_Feedback_Total_Deg;
    const float min_margin_deg = Small_Yaw_Target_Deg - Small_Yaw_Target_Min_Deg;
    const float max_margin_deg = Small_Yaw_Target_Max_Deg - Small_Yaw_Target_Deg;
    Small_Yaw_Target_Margin_Deg =
        (min_margin_deg < max_margin_deg) ? min_margin_deg : max_margin_deg;
    Small_Yaw_Target_Saturated = Small_Yaw_Target_Margin_Deg <= 0.001f;
    Follow_Required_Metric_Deg = static_cast<float>(std::fabs(Small_Yaw_Required_Deg));
    Follow_Feedback_Metric_Deg = std::fabs(Small_Yaw_Feedback_Deg);
    Follow_Metric_Deg = Follow_Required_Metric_Deg;
}

void Class_Dual_Yaw_Allocator::Update(const Struct_Dual_Yaw_Allocator_Input &input)
{
    /* [大YAW启动世界零点发布 2026-08-02]
     * 修改：保留IMU原始连续角用于诊断，但控制坐标改为“本次上板启动方向=0deg”；
     * 角度和角速度仍统一乘同一个方向参数，映射为俯视逆时针/向左为正。 */
    Big_Yaw_Raw_Total_Deg = input.big_yaw_sensor_total_deg;
    Big_Yaw_Startup_Zero_Raw_Deg = input.big_yaw_startup_zero_raw_deg;
    Big_Yaw_Startup_Zero_Valid = input.big_yaw_startup_zero_valid;
    Big_Yaw_Coordinate_Epoch = input.big_yaw_coordinate_epoch;
    Big_Yaw_IMU_Online = input.big_yaw_imu_online;
    Small_Yaw_Feedback_Ready = input.small_yaw_feedback_ready;
    Small_Yaw_Recovery_Active = input.small_yaw_recovery_active;
    Small_Yaw_Recovery_Fault = input.small_yaw_recovery_fault;
    Lower_State_Online = input.lower_state_online;
    Lower_State_Status = input.lower_state_status;
    Lower_State_IMU_Online = (Lower_State_Status & 0x01U) != 0U;
    Lower_State_Command_Online = (Lower_State_Status & 0x02U) != 0U;
    Lower_State_Motor_Feedback_Online = (Lower_State_Status & 0x04U) != 0U;
    Lower_State_Control_Armed = (Lower_State_Status & 0x08U) != 0U;
    Lower_State_Output_Allowed = (Lower_State_Status & 0x10U) != 0U;
    Lower_State_Standby = (Lower_State_Status & 0x20U) != 0U;
    Lower_State_Control_Fault = (Lower_State_Status & 0x40U) != 0U;
    Lower_Command_Ack_Recent = input.lower_command_ack_recent;
    Lower_Command_Ack_Lag = input.lower_command_ack_lag;
    Big_Yaw_State_Age_Ms = input.lower_state_age_ms;
    Manual_Yaw_Input = Clamp_Float(input.manual_yaw_input, -1.0f, 1.0f);
    // 仅依赖本地编码器。上电即记录，即使首次使用的是其他档位。
    if (!Startup_Small_Yaw_Valid && input.small_yaw_feedback_ready &&
        input.small_yaw_feedback_deg >= Small_Yaw_Target_Min_Deg &&
        input.small_yaw_feedback_deg <= Small_Yaw_Target_Max_Deg)
    {
        Startup_Small_Yaw_Deg = input.small_yaw_feedback_deg;
        Startup_Small_Yaw_Valid = true;
    }

    const bool numeric_valid = (!input.vision_target_valid || Yaw_Trapezoid::Finite(input.vision_gun_yaw_target_deg)) &&
                               Yaw_Trapezoid::Finite(input.big_yaw_sensor_total_deg) &&
                               Yaw_Trapezoid::Finite(input.big_yaw_startup_zero_raw_deg) &&
                               Yaw_Trapezoid::Finite(input.big_yaw_zeroed_total_deg) &&
                               Yaw_Trapezoid::Finite(input.big_yaw_zeroed_rate_dps) &&
                               Yaw_Trapezoid::Finite(input.small_yaw_feedback_deg);

    /* [外置IMU连续角跳变保护 2026-08-02]
     * 新增：若在线期间单个2ms周期出现不可能的连续角跳变，按坐标epoch改变处理；
     * 本周期撤销接管，下一有效周期重新以当前枪口方向无扰同步。 */
    Big_Yaw_Feedback_Jump_Deg = 0.0f;
    Big_Yaw_Feedback_Jump_Fault = false;
    if (numeric_valid && Big_Yaw_IMU_Online)
    {
        if (Big_Yaw_Last_Sample_Valid)
        {
            Big_Yaw_Feedback_Jump_Deg = static_cast<float>(
                USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN *
                (input.big_yaw_zeroed_total_deg - Big_Yaw_Last_Raw_Total_Deg));
            if (std::fabs(Big_Yaw_Feedback_Jump_Deg) >
                USER_TASK_DUAL_YAW_BIG_IMU_JUMP_LIMIT_DEG)
            {
                Big_Yaw_Feedback_Jump_Fault = true;
                ++Big_Yaw_Feedback_Jump_Count;
            }
        }
        Big_Yaw_Last_Raw_Total_Deg = input.big_yaw_zeroed_total_deg;
        Big_Yaw_Last_Sample_Valid = true;
    }
    else
    {
        Big_Yaw_Last_Sample_Valid = false;
    }

    if (numeric_valid)
    {
        Big_Yaw_Feedback_Total_Deg =
            USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN * input.big_yaw_zeroed_total_deg;
        Big_Yaw_Rate_Dps =
            USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN * input.big_yaw_zeroed_rate_dps;
        Small_Yaw_Feedback_Deg = input.small_yaw_feedback_deg;
        Gun_Yaw_Feedback_Total_Deg =
            Big_Yaw_Feedback_Total_Deg + static_cast<double>(Small_Yaw_Feedback_Deg);
    }
    else
    {
        Big_Yaw_Feedback_Total_Deg = 0.0;
        Big_Yaw_Rate_Dps = 0.0f;
        Small_Yaw_Feedback_Deg = 0.0f;
        Gun_Yaw_Feedback_Total_Deg = 0.0;
    }

    Lower_State_Feedback_Total_Deg =
        static_cast<double>(input.lower_state_yaw_actual_mdeg) * 0.001;
    Lower_State_Rate_Dps =
        static_cast<float>(input.lower_state_yaw_rate_dps10) * 0.1f;
    Lower_State_Echo_Error_Deg =
        Lower_State_Feedback_Total_Deg - Big_Yaw_Feedback_Total_Deg;

    // [2026-09-15] 运行中轻微超调不撤销小YAW接管，避免与Gimbal形成“越目标边界即清零”的循环。
    const bool small_yaw_inside_target_range = numeric_valid && Gimbal_Yaw_Policy::Can_Track(
        Small_Yaw_Feedback_Deg, Small_Yaw_Target_Min_Deg, Small_Yaw_Target_Max_Deg,
        input.small_yaw_control_synchronized);
    Coordinate_Valid = numeric_valid && Big_Yaw_IMU_Online &&
                       Big_Yaw_Startup_Zero_Valid && (Big_Yaw_Coordinate_Epoch != 0U) &&
                       Small_Yaw_Feedback_Ready && !Big_Yaw_Feedback_Jump_Fault;

    /* [小YAW/大YAW安全门拆分 2026-08-02]
     * 修复：本地小YAW接管不再依赖0x315；0x315只决定未来大YAW命令链是否具备条件。 */
    Block_Reason = Dual_Yaw_Block_None;
    if (input.standby)
    {
        Block_Reason = Dual_Yaw_Block_Standby;
    }
    else if (!numeric_valid)
    {
        Block_Reason = Dual_Yaw_Block_Nonfinite;
    }
    else if (!Big_Yaw_IMU_Online)
    {
        Block_Reason = Dual_Yaw_Block_Big_IMU;
    }
    else if (!Big_Yaw_Startup_Zero_Valid || (Big_Yaw_Coordinate_Epoch == 0U))
    {
        Block_Reason = Dual_Yaw_Block_World_Zero;
    }
    else if (Big_Yaw_Feedback_Jump_Fault)
    {
        Block_Reason = Dual_Yaw_Block_Big_IMU_Jump;
    }
    else if (!Small_Yaw_Feedback_Ready)
    {
        Block_Reason = Dual_Yaw_Block_Small_Feedback;
    }
    else if (Small_Yaw_Recovery_Active || Small_Yaw_Recovery_Fault ||
             !small_yaw_inside_target_range)
    {
        Block_Reason = Dual_Yaw_Block_Small_Recovery;
    }

    Small_Target_Control_Ready = Block_Reason == Dual_Yaw_Block_None;
    Feedback_Ready = Small_Target_Control_Ready;
    /* [大YAW启动握手死锁修复 2026-08-03]
     * 修复：发送“当前角、零速度HOLD”只要求本地坐标、下板状态、IMU、非待机和无故障，
     * 不再预先要求4310反馈在线；电机反馈本来就可能要在下板发送Enter后才出现。
     * 正式FOLLOW仍必须由0x315确认命令在线、电机反馈、armed、输出允许和ACK窗口，绝不降低运行期安全门。 */
    /* [恢复时保持大YAW 2026-09-15]
     * 正常越界恢复不等于坐标失效，不应把大YAW也撤销使能；仍保留遥控待机、反馈、IMU、下板故障全部底线。
     * 小YAW恢复故障/反馈丢失不享受此例外，照旧全部阻断。 */
    const bool recovery_hold_allowed = Coordinate_Valid && !input.standby &&
        !Small_Yaw_Recovery_Fault && (Small_Yaw_Recovery_Active || !small_yaw_inside_target_range);
    Big_Yaw_Command_Path_Ready = (Small_Target_Control_Ready || recovery_hold_allowed) &&
                                 Lower_State_Online && Lower_State_IMU_Online &&
                                 !Lower_State_Standby && !Lower_State_Control_Fault;
    Big_Yaw_Command_Request_Allowed =
        (USER_TASK_ENABLE_BIG_YAW_COMMAND_OUTPUT != 0) &&
        Big_Yaw_Command_Path_Ready;
    Big_Yaw_Command_Ready = Big_Yaw_Command_Request_Allowed &&
                            Lower_State_Command_Online &&
                            Lower_State_Motor_Feedback_Online &&
                            Lower_State_Control_Armed &&
                            Lower_State_Output_Allowed &&
                            Lower_Command_Ack_Recent;
    if (USER_TASK_ENABLE_BIG_YAW_COMMAND_OUTPUT == 0)
    {
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Output_Disabled;
    }
    else if (!Small_Target_Control_Ready && !recovery_hold_allowed) // [2026-09-15] 区分小轴恢复与大轴真正阻断。
    {
        Big_Yaw_Command_Block_Reason = Block_Reason;
    }
    else if (!Lower_State_Online)
    {
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Lower_State;
    }
    else if (!Lower_State_IMU_Online)
    {
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Lower_IMU;
    }
    else if (Lower_State_Standby)
    {
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Lower_Standby;
    }
    else if (Lower_State_Control_Fault)
    {
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Lower_Fault;
    }
    else if (!Lower_State_Motor_Feedback_Online)
    {
        /* [大YAW握手期诊断语义修复 2026-08-03]
         * 修改：HOLD握手可以继续发送，但在0x31出现前仍明确显示“下板电机反馈未就绪”，不能误报ACTIVE。 */
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Lower_Motor;
    }
    else if (!Lower_State_Command_Online || !Lower_State_Control_Armed ||
             !Lower_State_Output_Allowed || !Lower_Command_Ack_Recent)
    {
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Command_Ack;
    }
    else
    {
        Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_None;
    }

    if (!Feedback_Ready)
    {
        // [2026-09-15] 恢复HOLD只在入口锁存一次；每周期追随当前反馈会丧失抗底盘旋转能力。
        if (recovery_hold_allowed && !Recovery_Hold_Active)
            Recovery_Hold_Target_Deg = Big_Yaw_Feedback_Total_Deg;
        Recovery_Hold_Active = recovery_hold_allowed;
        Reset_To_Current_Feedback();
        if (Recovery_Hold_Active && Big_Yaw_Command_Request_Allowed)
        {
            Command_Tx_Mode = DUAL_YAW_PREVIEW_MODE_HOLD;
            Command_Preview_Mode = DUAL_YAW_PREVIEW_MODE_HOLD;
            Big_Yaw_Command_Handshake_State = Big_Yaw_Command_Ready ? 2U : 1U;
            // 电机重新握手时只发当前角；真正ACTIVE后才恢复锁存目标，避免跨启动跳变。
            if (!Big_Yaw_Command_Ready) Recovery_Hold_Target_Deg = Big_Yaw_Feedback_Total_Deg;
            Big_Yaw_Target_Total_Deg = Recovery_Hold_Target_Deg;
            Big_Yaw_Command_Tx_Target_Total_Deg = Recovery_Hold_Target_Deg;
            Big_Yaw_Target_Error_Deg = Recovery_Hold_Target_Deg - Big_Yaw_Feedback_Total_Deg;
        }
        Small_Target_Override_Requested = false;
        Small_Target_Override_Armed = false;
        Small_Target_Control_State = (USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE != 0) ?
            DUAL_YAW_SMALL_CONTROL_BLOCKED : DUAL_YAW_SMALL_CONTROL_DISABLED;
        Small_Target_Override_Block_Reason =
            (USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE != 0) ?
            Block_Reason : static_cast<uint8_t>(Dual_Yaw_Block_Output_Disabled); // [2026-09-15] 保持诊断类型一致，支持严格回归编译。
        Small_Target_Override_Armed_Last = false;
        return;
    }

    Recovery_Hold_Active = false; // [2026-09-15] 恢复完成后沿用既有无扰同步，不积累恢复期间的遥控目标。
    if (Chassis_Follow_Active && !input.chassis_follow_requested)
    {
        // 退出后从当前世界角重新分配，不追赶进入前的旧目标。
        Chassis_Follow_Active = false;
        Chassis_Turn_Dps = 0.0f;
        Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Gun_Yaw_Target_Total_Deg = Gun_Yaw_Feedback_Total_Deg;
        Reset_Profile(Big_Yaw_Target_Total_Deg);
    }
    if (!Synchronized)
    {
        /* [双YAW首次有效同步 2026-08-02]
         * 新增：无论IMU上电数值原点是多少，都把唯一枪口目标同步到实测枪口方向，实现方案A的启动无跳变。 */
        Gun_Yaw_Target_Total_Deg = Gun_Yaw_Feedback_Total_Deg;
        Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Small_Yaw_Required_Deg = Small_Yaw_Feedback_Deg;
        Small_Yaw_Target_Deg = Clamp_Float(Small_Yaw_Feedback_Deg,
                                           Small_Yaw_Target_Min_Deg,
                                           Small_Yaw_Target_Max_Deg);
        Gun_Yaw_Target_Rate_Dps = 0.0f;
        Gun_Yaw_Target_Applied_Rate_Dps = 0.0f;
        Big_Yaw_Target_Rate_Dps = 0.0f;
        Follow_Active = false;
        Follow_Entry_Source = Dual_Yaw_Follow_Entry_None;
        Follow_Required_Metric_Deg = static_cast<float>(std::fabs(Small_Yaw_Required_Deg));
        Follow_Feedback_Metric_Deg = std::fabs(Small_Yaw_Feedback_Deg);
        Follow_Metric_Deg = Follow_Required_Metric_Deg;
        Reset_Profile(Big_Yaw_Target_Total_Deg);
        Synchronized = true;
        ++Synchronize_Count;
        ++Small_Target_Rebase_Count;
    }
    else if (input.chassis_follow_requested)
    {
        Update_Chassis_Follow();
    }
    else if (input.cruise_requested && !input.vision_target_valid)
    {
        Update_Cruise(input);
    }
    else
    {
        if (Cruise_State != Dual_Yaw_Cruise_OFF)
        {
            // 视觉接管：世界分配轨迹从零速开始，不继承巡航世界转速。
            // 下板保留的底盘反向补偿构成关节速度基线，正常分配速度在其上叠加。
            // 非视觉退出仍沿用实测速度制动。
            Cruise_State = Dual_Yaw_Cruise_OFF;
            Gun_Yaw_Target_Total_Deg = Gun_Yaw_Feedback_Total_Deg;
            Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
            Reset_Profile(Big_Yaw_Target_Total_Deg);
            if (!input.vision_target_valid)
            {
                Big_Yaw_Profile_State.velocity = Big_Yaw_Rate_Dps;
                Follow_Braking = std::fabs(Big_Yaw_Rate_Dps) > 0.0f;
            }
        }
        /* [唯一枪口世界目标 2026-08-02]
         * 修改：右摇杆只更新一个连续枪口世界目标，不再选择或分别命令大小YAW电机。 */
        const float shaped_manual_yaw =
            Apply_Deadband(Manual_Yaw_Input, USER_TASK_DUAL_YAW_MANUAL_DEADBAND);
        Gun_Yaw_Target_Rate_Dps =
            shaped_manual_yaw * USER_TASK_DUAL_YAW_MANUAL_TARGET_RATE_DPS;
        const double gun_target_before_update_deg = Gun_Yaw_Target_Total_Deg;
        if (input.vision_target_valid)
        {
            // 视觉只替换唯一枪口目标的来源；继续经过下方可达域/限位/握手安全门。
            const double step = USER_TASK_DUAL_YAW_MANUAL_TARGET_RATE_DPS * DUAL_YAW_DT_S;
            Gun_Yaw_Target_Total_Deg = Move_Towards(Gun_Yaw_Target_Total_Deg,
                                                   input.vision_gun_yaw_target_deg, step);
            Gun_Yaw_Target_Rate_Dps = static_cast<float>(
                (Gun_Yaw_Target_Total_Deg - gun_target_before_update_deg) / DUAL_YAW_DT_S);
        }
        else
        {
            Gun_Yaw_Target_Total_Deg +=
                static_cast<double>(Gun_Yaw_Target_Rate_Dps * DUAL_YAW_DT_S);
        }

        /* [双YAW全时可达域反积分修复 2026-08-02]
         * 修复：无论大YAW是否ACTIVE，枪口目标始终限制在“大YAW实际反馈+小YAW可达区”；
         * 禁止500deg/s操作者目标对较慢的大YAW积累数百度旧目标，松杆后不会继续追赶隐藏历史。 */
        const double requested_small_deg =
            Gun_Yaw_Target_Total_Deg - Big_Yaw_Feedback_Total_Deg;
        const float reachable_small_deg = Clamp_Float(
            static_cast<float>(requested_small_deg),
            Small_Yaw_Target_Min_Deg,
            Small_Yaw_Target_Max_Deg);
        Target_Anti_Windup_Active =
            std::fabs(requested_small_deg - static_cast<double>(reachable_small_deg)) > 0.0001;
        // Preserve the double-precision world target when no clipping occurs;
        // rebuilding it through a float relative angle creates false motion at rest.
        if (Target_Anti_Windup_Active)
            Gun_Yaw_Target_Total_Deg =
                Big_Yaw_Feedback_Total_Deg + static_cast<double>(reachable_small_deg);
        Gun_Yaw_Target_Applied_Rate_Dps = static_cast<float>(
            (Gun_Yaw_Target_Total_Deg - gun_target_before_update_deg) / DUAL_YAW_DT_S);
        if (Target_Anti_Windup_Active && !Target_Anti_Windup_Active_Last)
        {
            ++Target_Anti_Windup_Count;
        }
        Target_Anti_Windup_Active_Last = Target_Anti_Windup_Active;

        Small_Yaw_Required_Deg =
            Gun_Yaw_Target_Total_Deg - Big_Yaw_Feedback_Total_Deg;
        const float required_abs_deg =
            static_cast<float>(std::fabs(Small_Yaw_Required_Deg));
        const float feedback_abs_deg = std::fabs(Small_Yaw_Feedback_Deg);
        Follow_Required_Metric_Deg = required_abs_deg;
        Follow_Feedback_Metric_Deg = feedback_abs_deg;
        Follow_Metric_Deg = Follow_Required_Metric_Deg;

        // Finish the allocation task independently of physical parking. A
        // rapid inward/reverse request can pass the whole confirmation window;
        // release that old task instead of waiting for a window it cannot revisit.
        if (Big_Yaw_Command_Ready && Follow_Active)
        {
            const float required = static_cast<float>(Small_Yaw_Required_Deg * Follow_Direction);
            const float feedback = Small_Yaw_Feedback_Deg * Follow_Direction;
            const float retain = USER_TASK_DUAL_YAW_FOLLOW_RETAIN_DEG;
            const float required_band = USER_TASK_DUAL_YAW_FOLLOW_EXIT_REQUIRED_BAND_DEG;
            if (required < retain - required_band)
            {
                Finish_Follow(2U);
            }
            else
            {
                const bool completed = std::fabs(required - retain) <= required_band &&
                    std::fabs(feedback - retain) <= USER_TASK_DUAL_YAW_FOLLOW_EXIT_FEEDBACK_BAND_DEG;
                Follow_Stop_Stable_Cycles = completed ? Follow_Stop_Stable_Cycles + 1U : 0U;
                if (Follow_Stop_Stable_Cycles >= USER_TASK_DUAL_YAW_FOLLOW_EXIT_STABLE_CYCLES)
                    Finish_Follow(1U);
            }
        }

        // Only a new 52deg demand starts a new task. A restart during the stop
        // tail keeps its current position/velocity, including on direction changes.
        if (!Follow_Active && Follow_Required_Metric_Deg >= USER_TASK_DUAL_YAW_FOLLOW_START_DEG)
        {
            Follow_Active = true;
            Follow_Braking = false;
            Follow_Entry_Source = Dual_Yaw_Follow_Entry_Target_Required;
            Follow_Direction = Small_Yaw_Required_Deg >= 0.0 ? 1 : -1;
            Follow_Stop_Stable_Cycles = 0U;
            ++Follow_Enter_Count;
        }

        // A missing ACK/armed gate still anchors the target and cancels velocity.
        // There is no background run-up and no forced startup velocity afterwards.
        if (!Big_Yaw_Command_Ready)
        {
            Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
            Big_Yaw_Target_Rate_Dps = 0.0f;
            Reset_Profile(Big_Yaw_Target_Total_Deg);
        }
        else if (Follow_Active || Follow_Braking)
        {
            const double old_rate = Big_Yaw_Profile_State.velocity;
            const float requested_rate = Follow_Active ? Follow_Direction * Follow_Desired_Rate(
                static_cast<float>(Small_Yaw_Required_Deg * Follow_Direction)) : 0.0f;
            Big_Yaw_Profile_Goal_Rate_Dps = requested_rate;

            // Brake through zero before accelerating in the opposite direction.
            // Each period has one bounded slope; position integrates that slope.
            const double rate_goal = old_rate * requested_rate < 0.0 ? 0.0 : requested_rate;
            const double limit = std::fabs(rate_goal) > std::fabs(old_rate) ?
                USER_TASK_DUAL_YAW_BIG_ACCEL_LIMIT_DPS2 : USER_TASK_DUAL_YAW_BIG_DECEL_LIMIT_DPS2;
            const double new_rate = Move_Towards(old_rate, rate_goal, limit * DUAL_YAW_DT_S);
            Big_Yaw_Profile_State.position += 0.5 * (old_rate + new_rate) * DUAL_YAW_DT_S;
            Big_Yaw_Profile_State.velocity = new_rate;
            if (!Yaw_Trapezoid::Finite(Big_Yaw_Profile_State.position) ||
                !Yaw_Trapezoid::Finite(new_rate))
            {
                Reset_To_Current_Feedback();
                Big_Yaw_Profile_Fault = true;
            }
            else
            {
                Big_Yaw_Target_Total_Deg = Big_Yaw_Profile_State.position;
                Big_Yaw_Target_Rate_Dps = static_cast<float>(new_rate);
                Big_Yaw_Profile_Acceleration_Dps2 = static_cast<float>((new_rate - old_rate) / DUAL_YAW_DT_S);
                Big_Yaw_Profile_Goal_Total_Deg = Follow_Active ? Gun_Yaw_Target_Total_Deg -
                    Follow_Direction * USER_TASK_DUAL_YAW_FOLLOW_RETAIN_DEG : Big_Yaw_Target_Total_Deg;
                if (Follow_Braking && new_rate == 0.0) Follow_Braking = false;
            }
        }
        else
        {
            // HOLD retains the integrated endpoint. The task can finish with a
            // nonzero rate, but this branch is reached only after its smooth tail.
            Big_Yaw_Target_Rate_Dps = 0.0f;
            Big_Yaw_Profile_Goal_Total_Deg = Big_Yaw_Target_Total_Deg;
            Big_Yaw_Profile_Goal_Rate_Dps = 0.0f;
            Big_Yaw_Profile_Acceleration_Dps2 = 0.0f;
        }

        Small_Yaw_Required_Deg =
            Gun_Yaw_Target_Total_Deg - Big_Yaw_Feedback_Total_Deg;
        Small_Yaw_Target_Deg = Clamp_Float(
            static_cast<float>(Small_Yaw_Required_Deg),
            Small_Yaw_Target_Min_Deg,
            Small_Yaw_Target_Max_Deg);
    }

    const float min_margin_deg = Small_Yaw_Target_Deg - Small_Yaw_Target_Min_Deg;
    const float max_margin_deg = Small_Yaw_Target_Max_Deg - Small_Yaw_Target_Deg;
    Small_Yaw_Target_Margin_Deg =
        (min_margin_deg < max_margin_deg) ? min_margin_deg : max_margin_deg;
    Small_Yaw_Target_Saturated = Small_Yaw_Target_Margin_Deg <= 0.001f;
    Gun_Yaw_Target_Error_Deg =
        Gun_Yaw_Target_Total_Deg - Gun_Yaw_Feedback_Total_Deg;
    Big_Yaw_Target_Error_Deg =
        Big_Yaw_Target_Total_Deg - Big_Yaw_Feedback_Total_Deg;
    Command_Preview_Mode = Chassis_Follow_Active ? DUAL_YAW_PREVIEW_MODE_RELATIVE_HOLD :
        Cruise_State == Dual_Yaw_Cruise_SCAN ? DUAL_YAW_PREVIEW_MODE_CRUISE :
        (Cruise_State == Dual_Yaw_Cruise_ALIGN || Follow_Active || Follow_Braking) ?
        DUAL_YAW_PREVIEW_MODE_FOLLOW : DUAL_YAW_PREVIEW_MODE_HOLD;

    /* [0x313实际发送仲裁 2026-08-02]
     * 新增：阻断时发DISABLED；具备基础链路但未完成握手时只发“当前反馈、零前馈”的HOLD；
     * armed与ACK确认后才发送分配器的HOLD/FOLLOW目标。预览量与真实下发量分开，便于CLion核对。 */
    if (!Big_Yaw_Command_Request_Allowed)
    {
        Command_Tx_Mode = DUAL_YAW_PREVIEW_MODE_DISABLED;
        Big_Yaw_Command_Handshake_State = 0U;
        Big_Yaw_Command_Tx_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Big_Yaw_Command_Tx_Rate_Dps = 0.0f;
        Big_Yaw_Follow_Output_Active = false;
    }
    else if (!Big_Yaw_Command_Ready)
    {
        Command_Tx_Mode = DUAL_YAW_PREVIEW_MODE_HOLD;
        Big_Yaw_Command_Handshake_State = 1U;
        Big_Yaw_Command_Tx_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Big_Yaw_Command_Tx_Rate_Dps = 0.0f;
        Big_Yaw_Follow_Output_Active = false;
    }
    else
    {
        Command_Tx_Mode = Command_Preview_Mode;
        Big_Yaw_Command_Handshake_State = 2U;
        Big_Yaw_Command_Tx_Target_Total_Deg = Big_Yaw_Target_Total_Deg;
        Big_Yaw_Command_Tx_Rate_Dps = Chassis_Follow_Active ? Chassis_Turn_Dps : Big_Yaw_Target_Rate_Dps;
        Big_Yaw_Follow_Output_Active =
            Command_Tx_Mode == DUAL_YAW_PREVIEW_MODE_FOLLOW;
    }

    /* [小YAW接管请求/确认握手观测 2026-08-02]
     * 新增：分配器只发布请求和同步序号；只有Gimbal报告已同步、已应用且Ack匹配时才标记ACTIVE。 */
    Small_Target_Override_Requested =
        (USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE != 0) &&
        Feedback_Ready && Synchronized;
    Small_Target_Override_Armed = Small_Target_Override_Requested &&
        input.small_yaw_control_synchronized &&
        input.small_target_override_active &&
        (input.small_target_ack_seq == Synchronize_Count);
    if (USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE == 0)
    {
        Small_Target_Control_State = DUAL_YAW_SMALL_CONTROL_DISABLED;
        Small_Target_Override_Block_Reason = Dual_Yaw_Block_Output_Disabled;
    }
    else if (!Small_Target_Override_Requested)
    {
        Small_Target_Control_State = DUAL_YAW_SMALL_CONTROL_BLOCKED;
        Small_Target_Override_Block_Reason = Block_Reason;
    }
    else if (!Small_Target_Override_Armed)
    {
        Small_Target_Control_State = DUAL_YAW_SMALL_CONTROL_SYNCING;
        Small_Target_Override_Block_Reason = Dual_Yaw_Block_Takeover_Sync;
    }
    else
    {
        Small_Target_Control_State = DUAL_YAW_SMALL_CONTROL_ACTIVE;
        Small_Target_Override_Block_Reason = Dual_Yaw_Block_None;
    }
    if (Small_Target_Override_Armed && !Small_Target_Override_Armed_Last)
    {
        ++Small_Target_Takeover_Count;
    }
    Small_Target_Override_Armed_Last = Small_Target_Override_Armed;
    /* [巡航摆动前馈 2026-11-26]
     * 旧代码在扫描时强制前馈为0；现在扫描要维持世界等速摆动（相对速率约±37/±135deg/s），
     * 必须保留“世界目标速度-大YAW实测速度”的同一前馈，否则只剩位置环追赶，实际幅值会缩水。 */
    Small_Yaw_Relative_Feedforward_Dps = Small_Target_Override_Armed && !Chassis_Follow_Active ? Clamp_Float(
        USER_TASK_DUAL_YAW_SMALL_RATE_FF_GAIN * (Gun_Yaw_Target_Applied_Rate_Dps - Big_Yaw_Rate_Dps),
        -USER_TASK_DUAL_YAW_SMALL_RATE_FF_LIMIT_DPS,
         USER_TASK_DUAL_YAW_SMALL_RATE_FF_LIMIT_DPS) : 0.0f;
}

void Class_Dual_Yaw_Allocator::Update_Chassis_Follow()
{
    if (!Chassis_Follow_Active)
    {
        Chassis_Follow_Active = true;
        Cruise_State = Dual_Yaw_Cruise_OFF;
        Follow_Active = false;
        Follow_Entry_Source = Dual_Yaw_Follow_Entry_None;
        Target_Anti_Windup_Active = Target_Anti_Windup_Active_Last = false;
        Small_Yaw_Target_Deg = Clamp_Float(Small_Yaw_Feedback_Deg,
            Small_Yaw_Target_Min_Deg, Small_Yaw_Target_Max_Deg);
        Reset_Profile(Big_Yaw_Feedback_Total_Deg);
    }
    Chassis_Turn_Dps = Apply_Deadband(Manual_Yaw_Input, USER_TASK_DUAL_YAW_MANUAL_DEADBAND)
        * USER_TASK_CHASSIS_FOLLOW_TURN_DPS;
    if (Startup_Small_Yaw_Valid)
        Small_Yaw_Target_Deg = static_cast<float>(Move_Towards(Small_Yaw_Target_Deg,
            Startup_Small_Yaw_Deg, USER_TASK_CHASSIS_FOLLOW_RETURN_DPS * DUAL_YAW_DT_S));
    Small_Yaw_Required_Deg = Small_Yaw_Target_Deg;
    // 世界坐标只作同步和观测，两个关节目标不随整车航向积分。
    Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
    Big_Yaw_Target_Rate_Dps = 0.0f;
    Gun_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg + Small_Yaw_Target_Deg;
    Gun_Yaw_Target_Rate_Dps = Gun_Yaw_Target_Applied_Rate_Dps = Big_Yaw_Rate_Dps;
}

/* 巡航仅是无视觉目标时的目标来源，不增加目标识别/接管判据。
 * [2026-11-26] 扫描阶段除了 Pitch 摆动，小YAW也相对大YAW在±幅值之间往返；
 * 大YAW目标始终等于实测反馈，运动仍由下板mode=3按底盘执行指令生成。 */
void Class_Dual_Yaw_Allocator::Update_Cruise(const Struct_Dual_Yaw_Allocator_Input &input)
{
    if (Cruise_State == Dual_Yaw_Cruise_OFF)
    {
        Cruise_State = Dual_Yaw_Cruise_ALIGN;
        Cruise_Gun_Hold_Deg = Gun_Yaw_Feedback_Total_Deg;
        // [2026-11-26] 每次重新进入巡航都从幅值0、方向+1开始，摆动起点在ALIGN完成时再按实测角重取。
        Cruise_Small_Yaw_Sweep_Deg = 0.0f;
        Cruise_Small_Yaw_Direction = 1;
        Cruise_Small_Yaw_Sweep_Rate_Dps = 0.0f;
        Cruise_Small_Yaw_World_Rate_Limited = false;
        Follow_Active = false;
        Follow_Entry_Source = Dual_Yaw_Follow_Entry_None;
        Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Reset_Profile(Big_Yaw_Target_Total_Deg);
    }

    if (Cruise_State == Dual_Yaw_Cruise_ALIGN)
    {
        // 小YAW沿用正常枪口保持/摇杆索敌；大YAW以200deg/s追向枪口。
        Gun_Yaw_Target_Rate_Dps = Apply_Deadband(input.manual_yaw_input,
            USER_TASK_DUAL_YAW_MANUAL_DEADBAND) * USER_TASK_DUAL_YAW_MANUAL_TARGET_RATE_DPS;
        Cruise_Gun_Hold_Deg += Gun_Yaw_Target_Rate_Dps * DUAL_YAW_DT_S;
        Gun_Yaw_Target_Total_Deg = Cruise_Gun_Hold_Deg;
        Gun_Yaw_Target_Applied_Rate_Dps = Gun_Yaw_Target_Rate_Dps;
        const double previous = Big_Yaw_Target_Total_Deg;
        Big_Yaw_Target_Total_Deg = Move_Towards(previous, Cruise_Gun_Hold_Deg,
            USER_TASK_CRUISE_ALIGN_RATE_DPS * DUAL_YAW_DT_S);
        Big_Yaw_Target_Rate_Dps = static_cast<float>(
            (Big_Yaw_Target_Total_Deg - previous) / DUAL_YAW_DT_S);
        // 唯一对齐完成条件：实际小YAW相对中心误差<7deg，不增加确认周期。
        if (std::fabs(Small_Yaw_Feedback_Deg) < USER_TASK_CRUISE_ALIGN_ERROR_DEG)
        {
            Cruise_State = Dual_Yaw_Cruise_SCAN;
            /* [摆动起点 2026-11-26] 从实测小YAW角开始摆动，避免把目标从残余对齐角
             * 一步跳到0deg；后续仍以中位0deg为中心在±幅值之间往返。 */
            Cruise_Small_Yaw_Sweep_Deg = Clamp_Float(Small_Yaw_Feedback_Deg,
                Small_Yaw_Target_Min_Deg, Small_Yaw_Target_Max_Deg);
            /* [慢段起步 2026-11-26] 首段取顺着大YAW世界转向的慢段，避免从残余对齐角
             * 直接用约135deg/s的快段甩到端点；大YAW世界速率为0时两段同速，方向取+1。 */
            Cruise_Small_Yaw_Direction = (Big_Yaw_Rate_Dps >= 0.0f) ? 1 : -1;
            Cruise_Small_Yaw_Sweep_Rate_Dps = 0.0f;
            Cruise_Small_Yaw_World_Rate_Limited = false;
        }
    }

    if (Cruise_State == Dual_Yaw_Cruise_SCAN)
    {
        /* [世界等速扫描 2026-11-26]
         * 大YAW目标仍等于实测反馈：mode=3由下板按同周期底盘执行指令维持原有世界慢转。
         * 大YAW世界转速R不为0时，若小YAW固定按相对速度摆，枪口世界速度会出现 R±V 的
         * 明显快慢差；这里按实测R反算相对速率 rel = 方向*世界速率 - R，
         * 使两段世界速度都等于 USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS。
         * R约49deg/s、世界速率86deg/s时，相对速度约37/135deg/s，相对幅值仍为±37deg，
         * 平均世界转速仍为R，全向覆盖周期不变。 */
        const float sweep_limit = Clamp_Float(USER_TASK_CRUISE_SMALL_YAW_SWEEP_DEG,
            0.0f, Small_Yaw_Target_Max_Deg);
        // 实测速率按大YAW轨迹上限夹一次，防止IMU瞬时野值把摆动目标直接甩到端点。
        const float measured_big_rate = Clamp_Float(Big_Yaw_Rate_Dps,
            -USER_TASK_DUAL_YAW_BIG_TARGET_RATE_LIMIT_DPS,
             USER_TASK_DUAL_YAW_BIG_TARGET_RATE_LIMIT_DPS);
        // |R|>=世界速率时慢段相对速度会反向，夹到 |R|+5 保证目标始终能走到端点。
        const float requested_world_rate = USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS;
        const float minimum_world_rate = std::fabs(measured_big_rate) + 5.0f;
        const float world_rate = (requested_world_rate > minimum_world_rate) ?
            requested_world_rate : minimum_world_rate;
        Cruise_Small_Yaw_World_Rate_Limited = (world_rate > requested_world_rate);
        const float relative_rate = static_cast<float>(Cruise_Small_Yaw_Direction) *
            world_rate - measured_big_rate;
        const float previous_sweep_deg = Cruise_Small_Yaw_Sweep_Deg;
        Cruise_Small_Yaw_Sweep_Deg = Cruise_Motion::Advance_Sweep_Rate(
            previous_sweep_deg, Cruise_Small_Yaw_Direction, relative_rate,
            DUAL_YAW_DT_S, -sweep_limit, sweep_limit);
        Cruise_Small_Yaw_Sweep_Rate_Dps = static_cast<float>(
            (Cruise_Small_Yaw_Sweep_Deg - previous_sweep_deg) / DUAL_YAW_DT_S);
        Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Big_Yaw_Target_Rate_Dps = 0.0f;
        Gun_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg +
            static_cast<double>(Cruise_Small_Yaw_Sweep_Deg);
        Gun_Yaw_Target_Rate_Dps = Big_Yaw_Rate_Dps + Cruise_Small_Yaw_Sweep_Rate_Dps;
        Gun_Yaw_Target_Applied_Rate_Dps = Big_Yaw_Rate_Dps + Cruise_Small_Yaw_Sweep_Rate_Dps;
    }

    // 复用原有命令就绪处理，不在未执行时积累轨迹。
    if (!Big_Yaw_Command_Ready)
    {
        Big_Yaw_Target_Total_Deg = Big_Yaw_Feedback_Total_Deg;
        Big_Yaw_Target_Rate_Dps = 0.0f;
    }
    Small_Yaw_Required_Deg = Gun_Yaw_Target_Total_Deg - Big_Yaw_Feedback_Total_Deg;
    Small_Yaw_Target_Deg = Clamp_Float(static_cast<float>(Small_Yaw_Required_Deg),
        Small_Yaw_Target_Min_Deg, Small_Yaw_Target_Max_Deg);
    Big_Yaw_Profile_State.position = Big_Yaw_Target_Total_Deg;
    Big_Yaw_Profile_State.velocity = Cruise_State == Dual_Yaw_Cruise_SCAN ?
        Big_Yaw_Rate_Dps : Big_Yaw_Target_Rate_Dps;
    Big_Yaw_Profile_Goal_Total_Deg = Big_Yaw_Target_Total_Deg;
    Big_Yaw_Profile_Goal_Rate_Dps = Big_Yaw_Target_Rate_Dps;
    Target_Anti_Windup_Active = false;
    Target_Anti_Windup_Active_Last = false;
}
