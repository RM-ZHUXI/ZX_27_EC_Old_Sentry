/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_gimbal.cpp
  * @brief          : 云台总控实现（硬跟手 + 编码器回零 + IMU 接管版）。
  * @date           : 2026/4/18
  ******************************************************************************
  */
/* USER CODE END Header */

#include "rbt_gimbal.h"
#include "rbt_yaw_trapezoid_profile.h"
#include "rbt_cruise_motion.h"
#include "task_config.h"
#include <cmath>

#ifndef USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL
#define USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL 1
#endif
#ifndef USER_TASK_YAW_DM_IMU_SIGN
#define USER_TASK_YAW_DM_IMU_SIGN (1.0f)
#endif
#ifndef USER_TASK_PITCH_DM_IMU_SIGN
#define USER_TASK_PITCH_DM_IMU_SIGN (-1.0f)
#endif
#ifndef USER_TASK_YAW_BOARD_IMU_RATE_SIGN
#define USER_TASK_YAW_BOARD_IMU_RATE_SIGN (1.0f)
#endif

namespace
{
constexpr float GIMBAL_DT = 0.002f;
constexpr uint32_t GIMBAL_FEEDBACK_TIMEOUT_MS = 120U;
/* [Small-yaw feedback timeout 2026-08-01]
 * Added a dedicated 50 ms 0x205 deadline; this removes the legacy worst-case
 * 100 ms interval in which a disconnected small-yaw could still be driven. */
constexpr uint32_t SMALL_YAW_FEEDBACK_TIMEOUT_MS = 50U;
constexpr uint32_t GIMBAL_IMU_TIMEOUT_MS = 25U;
constexpr float YAW_MANUAL_STEP_DEG = 1.00f;
constexpr float PITCH_MANUAL_STEP_DEG = 1.00f;  /* 仅保留给鼠标/兼容逻辑，VT13 俯仰主控改为绝对角度映射 */
constexpr float YAW_MOUSE_GAIN = 0.0060f;   /* v键鼠：本板本地YAW备用增益；下板YAW见 ita_board_link.cpp */
constexpr float PITCH_MOUSE_GAIN = 0.0015f;
constexpr float PITCH_KEY_MOUSE_DEADBAND_COUNT = 1.0f; /* v键鼠：降低鼠标小位移死区，减少一顿一顿 */
constexpr float PITCH_KEY_MOUSE_PER_COUNT_DEG = 0.0016f; /* S档键鼠：每count更细，减少目标跳变 */
constexpr float PITCH_KEY_MOUSE_STEP_MAX_DEG = 0.18f;    /* 限制单包鼠标脉冲造成的目标跳变 */
constexpr float YAW_TARGET_STEP_MAX = 1.30f;
constexpr float PITCH_TARGET_STEP_MAX = 0.71f;  /* v29：目标角推进略收，先保证回零/中位附近不过冲 */
constexpr float PITCH_TARGET_STEP_FINE = 0.240f;
constexpr float PITCH_VT13_EXPO = 0.25f;           /* 中位仍细，但减少中位附近“拖泥带水” */
constexpr float PITCH_ABS_ZERO_SNAP = 0.0f;        /* v15：去掉中位硬吸附，避免过零点出现“档位感” */
constexpr float PITCH_ABS_MOUSE_TRIM_MAX_DEG = 2.0f; /* 对应式：鼠标仅作为零点附近微调偏置 */
/* [Pitch遥控器增量控制 2026-11-01] 满杆目标角速率73deg/s；用控制周期换算，每2ms最多推进0.146deg。 */
constexpr float PITCH_INC_RATE_LIMIT_DPS = 370.0f;
constexpr float PITCH_INC_PER_CYCLE_DEG = PITCH_INC_RATE_LIMIT_DPS * GIMBAL_DT;
constexpr float PITCH_INC_MOUSE_PER_COUNT = 0.0025f; /* 增量式鼠标细调 */
constexpr float AUTOAIM_YAW_STEP_MAX = 1.80f;
constexpr float AUTOAIM_PITCH_STEP_MAX = 0.55f;
/* [Small-yaw command range 2026-08-01]
 * Reused the centralized relative-coordinate limits so target generation and
 * the later dual-yaw allocator cannot silently use different small-yaw units. */
constexpr float YAW_MIN_DEG = Gimbal_Tune::SMALL_YAW_TARGET_MIN_DEG;
constexpr float YAW_MAX_DEG = Gimbal_Tune::SMALL_YAW_TARGET_MAX_DEG;
constexpr float PITCH_MIN_DEG = Gimbal_Tune::PITCH_TARGET_MIN_DEG;
constexpr float PITCH_MAX_DEG = Gimbal_Tune::PITCH_TARGET_MAX_DEG;
/* [巡航Pitch摆动区间 2026-11-26] 只允许0deg~-21deg；上下顺序必须正确，
 * 且仍要落在正常闭环使用的软件目标限位内，否则由编译期直接拒绝。 */
static_assert(USER_TASK_CRUISE_PITCH_TOP_DEG > USER_TASK_CRUISE_PITCH_BOTTOM_DEG,
              "Cruise pitch sweep top must be above bottom");
static_assert(USER_TASK_CRUISE_PITCH_BOTTOM_DEG >= PITCH_MIN_DEG &&
              USER_TASK_CRUISE_PITCH_TOP_DEG <= PITCH_MAX_DEG,
              "Cruise pitch sweep must stay inside the gimbal pitch target limits");
constexpr float PITCH_CONTROL_ZERO_DEG_LOCAL = Gimbal_Tune::PITCH_CONTROL_ZERO_DEG;
constexpr float PITCH_FEEDBACK_CLAMP_MIN_DEG_LOCAL = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MIN_DEG;
constexpr float PITCH_FEEDBACK_CLAMP_MAX_DEG_LOCAL = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MAX_DEG;
constexpr float YAW_HOME_ENCODER_DEG = 0.0f;
constexpr float PITCH_HOME_ENCODER_DEG = USER_TASK_GIMBAL_PITCH_TARGET_ZERO_DEG;  /* 仅用于退出待机后的编码器安全回零 */
constexpr float PITCH_ENCODER_ZERO_DEG = USER_TASK_GIMBAL_PITCH_ENCODER_ZERO_DEG;
constexpr float HOME_YAW_TOLERANCE_DEG = 0.8f;
constexpr float HOME_PITCH_TOLERANCE_DEG = 0.8f;
constexpr float HOME_PITCH_SPEED_TOLERANCE_DPS = 8.0f;
constexpr uint32_t HOME_STABLE_TIME_MS = 120U;
constexpr bool GIMBAL_YAW_LOCAL_ENABLED = (USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL != 0);
// 1.2 本板双 YAW6020：参考 dm_hc02 的 YAW 角度环/速度环参数。
// 角度单位统一为 deg，速度单位统一为 deg/s，电流单位为 DJI 原始 raw。
constexpr float YAW_ANGLE_KP_DM = 18.0f;
constexpr float YAW_ANGLE_OUT_MAX_DPS_DM = 540.0f;
constexpr float YAW_SPEED_KP_DM = 5000.0f / 57.29577951308232f;  // dm_hc02: 5000 raw/(rad/s)
constexpr float YAW_SPEED_DEADBAND_DPS_DM = 0.06f * 57.29577951308232f;
constexpr float YAW_CURRENT_LIMIT_RAW_DM = 15000.0f;
constexpr float YAW_CURRENT_SLEW_RAW_PER_CYCLE_DM = 4000.0f;      // dm_hc02: 2000 raw/ms，本工程 2ms 控制周期
/* PITCH BOARD_IMU/PID 调参参数已经移动到 rbt_gimbal.h：
 * - Gimbal_Tune：需要经常改的参数；
 * - Gimbal_Fixed：固定保护参数，通常不要改。
 */
using namespace Gimbal_Tune;
using namespace Gimbal_Fixed;

/* 编码器/BOARD_IMU 都统一走同一套 PITCH 一拖四电流环级联控制。 */

inline bool Gimbal_Is_Finite(float value)
{
    return std::isfinite(value);
}

}

float Class_Gimbal::Clamp_Float(float value, float min_value, float max_value) const
{
    if (!Gimbal_Is_Finite(value)) return min_value;
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

float Class_Gimbal::Wrap_Deg(float deg) const
{
    if (!Gimbal_Is_Finite(deg)) return 0.0f;
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

float Class_Gimbal::Apply_Deadband(float value, float deadband) const
{
    if (value > deadband) return (value - deadband) / (1.0f - deadband);
    if (value < -deadband) return (value + deadband) / (1.0f - deadband);
    return 0.0f;
}

float Class_Gimbal::Move_Towards(float current, float target, float step) const
{
    if (target > current + step) return current + step;
    if (target < current - step) return current - step;
    return target;
}

float Class_Gimbal::Shape_Expo(float value, float expo) const
{
    const float abs_value = std::fabs(value);
    return (1.0f - expo) * value + expo * value * abs_value * abs_value;
}

bool Class_Gimbal::Is_Yaw_Imu_Ready() const
{
    switch (Yaw_Imu_Source)
    {
        case Imu_Source_DM:
#if USER_TASK_ENABLE_DM_IMU
            return (DM_IMU_Device != nullptr) && DM_IMU_Device->Is_Alive(GIMBAL_IMU_TIMEOUT_MS);
#else
            return false;
#endif
        case Imu_Source_Board:
#if USER_TASK_ENABLE_BOARD_IMU
            return (Board_IMU_Device != nullptr) &&
                   Board_IMU_Device->Is_Alive(GIMBAL_IMU_TIMEOUT_MS) &&
                   Board_IMU_Device->Is_Kalman_Ready();
#else
            return false;
#endif
        default:
            return false;
    }
}

bool Class_Gimbal::Is_Pitch_Imu_Ready() const
{
    switch (Pitch_Imu_Source)
    {
        case Imu_Source_DM:
#if USER_TASK_ENABLE_DM_IMU
            return (DM_IMU_Device != nullptr) && DM_IMU_Device->Is_Alive(GIMBAL_IMU_TIMEOUT_MS);
#else
            return false;
#endif
        case Imu_Source_Board:
#if USER_TASK_ENABLE_BOARD_IMU
            if ((Board_IMU_Device == nullptr) ||
                !Board_IMU_Device->Is_Alive(GIMBAL_IMU_TIMEOUT_MS) ||
                !Board_IMU_Device->Is_Kalman_Ready())
            {
                return false;
            }
            {
                const float pitch = Board_IMU_Device->Get_Pitch();
                const float pitch_filtered = Board_IMU_Device->Get_Control_Pitch_Filtered_Deg();
                const float pitch_rate = Board_IMU_Device->Get_Kalman_Gyro_Y_Dps();
                return Gimbal_Is_Finite(pitch) &&
                       Gimbal_Is_Finite(pitch_filtered) &&
                       Gimbal_Is_Finite(pitch_rate) &&
                       (pitch >= Gimbal_Tune::PITCH_BOARD_IMU_VALID_MIN_DEG) &&
                       (pitch <= Gimbal_Tune::PITCH_BOARD_IMU_VALID_MAX_DEG);
            }
#else
            return false;
#endif
        default:
            return false;
    }
}

bool Class_Gimbal::Is_Imu_Ready() const
{
    return Is_Yaw_Imu_Ready() || Is_Pitch_Imu_Ready();
}

bool Class_Gimbal::Should_Use_Yaw_Imu_Control() const
{
    return (!Standby_Mode) &&
           (!Homing_Active) &&
           Yaw_Imu_Feedback_Enabled &&
           (Yaw_Imu_Source != Imu_Source_None) &&
           Is_Yaw_Imu_Ready();
}

bool Class_Gimbal::Should_Use_Pitch_Imu_Control() const
{
    return (!Standby_Mode) &&
           (!Homing_Active) &&
           Pitch_Imu_Feedback_Enabled &&
           (Pitch_Imu_Source != Imu_Source_None) &&
           Is_Pitch_Imu_Ready();
}

void Class_Gimbal::Sync_Pitch_Control_To_Feedback()
{
    float pitch_feedback_raw = Get_Pitch_Feedback_Deg();
    if (!Gimbal_Is_Finite(pitch_feedback_raw))
    {
        pitch_feedback_raw = Get_Pitch_Encoder_Feedback_Deg();
    }
    const float pitch_feedback = Clamp_Float(pitch_feedback_raw, PITCH_MIN_DEG, PITCH_MAX_DEG);
    Target_Pitch = pitch_feedback;
    Last_Pitch_Feedback = pitch_feedback;
    Debug_Pitch_Feedback_Deg = pitch_feedback;
    Debug_Pitch_Feedback_Dps = 0.0f;
    Debug_Pitch_Target_Speed = 0.0f;

    Pitch_Motor.Sync_Control(Target_Pitch, 0.0f, Debug_Pitch_Feedback_Source);
    Pitch_Current_Command = 0.0f;
}

void Class_Gimbal::Refresh_Imu_Control_State()
{
    const bool old_pitch_imu_control = Use_Pitch_Imu_Control;

    Use_Yaw_Imu_Control = Should_Use_Yaw_Imu_Control();
    Use_Pitch_Imu_Control = Should_Use_Pitch_Imu_Control();
    Use_Imu_Control = Use_Yaw_Imu_Control || Use_Pitch_Imu_Control;

    Imu_Feedback_Enabled = Yaw_Imu_Feedback_Enabled || Pitch_Imu_Feedback_Enabled;
    if (Pitch_Imu_Source != Imu_Source_None)
    {
        Active_Imu_Source = Pitch_Imu_Source;
    }
    else
    {
        Active_Imu_Source = Yaw_Imu_Source;
    }

    if ((!Standby_Mode) && (!Homing_Active) && (old_pitch_imu_control != Use_Pitch_Imu_Control))
    {
        Sync_Pitch_Control_To_Feedback();
    }
}

void Class_Gimbal::Update_Board_Imu_Ctrl_Filter()
{
#if USER_TASK_ENABLE_BOARD_IMU
    if (Board_IMU_Device != nullptr)
    {
        Board_IMU_Device->Update_Control_Filter(Get_Pitch_Imu_Rate_Raw_Dps());
    }
#endif
}

bool Class_Gimbal::Is_Yaw_Feedback_Ready() const
{
    /* 上板有限位 YAW 是独立轴：只用于本板 6020 编码器限角控制。
     * 下板真正 360° YAW 使用 Board_Link 0x312 发送的 IMU yaw_total/yaw_rate 控制，
     * 因此 YAW ready 不允许再卡住 PITCH 输出。
     */
    if (!GIMBAL_YAW_LOCAL_ENABLED)
    {
        return true;
    }

    /* [Small-yaw feedback safety 2026-08-01]
     * Require both the legacy alive flag and a fresh 0x205 timestamp. Also
     * reject angles that cannot belong to the measured mechanical envelope. */
    const uint32_t yaw_feedback_age_ms = HAL_GetTick() - Yaw_Motor.Get_Last_Rx_Tick();
    const float small_yaw_rel_deg = Get_Yaw_Encoder_Feedback_Deg();
    const bool yaw_coordinate_ok = Gimbal_Is_Finite(small_yaw_rel_deg) &&
        (small_yaw_rel_deg >= (Gimbal_Tune::SMALL_YAW_MECHANICAL_RIGHT_LIMIT_DEG -
                               Gimbal_Tune::SMALL_YAW_MECHANICAL_VALID_MARGIN_DEG)) &&
        (small_yaw_rel_deg <= (Gimbal_Tune::SMALL_YAW_MECHANICAL_LEFT_LIMIT_DEG +
                               Gimbal_Tune::SMALL_YAW_MECHANICAL_VALID_MARGIN_DEG));
    const bool yaw_motor_ok = (Yaw_Motor.Get_Status() == Motor_DJI_Status_ENABLE) &&
                              (Yaw_Motor.Get_Last_Rx_Tick() != 0U) &&
                              (yaw_feedback_age_ms <= SMALL_YAW_FEEDBACK_TIMEOUT_MS) &&
                              yaw_coordinate_ok;
    const bool yaw_requires_imu = Yaw_Imu_Feedback_Enabled && (Yaw_Imu_Source != Imu_Source_None);
    const bool yaw_imu_ok = (!yaw_requires_imu) || Is_Yaw_Imu_Ready();
    return yaw_motor_ok && yaw_imu_ok;
}

bool Class_Gimbal::Is_Pitch_Feedback_Ready() const
{
    /* PITCH ready 只看 PITCH 自己：4310 反馈 + PITCH 选用的 IMU 反馈。
     * 这里故意不检查 YAW6020，避免上板有限位 YAW 离线时把 PITCH 一起清零。
     */
    const uint32_t now = HAL_GetTick();
    // [2026-09-15] 必须确实收到过反馈；不能把初值Last_Rx_Tick=0误当成上电120ms内在线。
    const bool pitch_motor_rx_ok = (Pitch_Motor.Feedback_Rx_Count != 0U) &&
        ((now - Pitch_Motor.Get_Last_Rx_Tick()) <= GIMBAL_FEEDBACK_TIMEOUT_MS);
    const bool pitch_requires_imu = Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None);
    const bool pitch_imu_ok = (!pitch_requires_imu) || Is_Pitch_Imu_Ready();
    return pitch_motor_rx_ok && pitch_imu_ok;
}

bool Class_Gimbal::Is_Feedback_Ready() const
{
    return Is_Yaw_Feedback_Ready() && Is_Pitch_Feedback_Ready();
}

float Class_Gimbal::Get_Yaw_Encoder_Feedback_Deg() const
{
    /* [Small-yaw mechanical zero 2026-08-01]
     * Convert the wrapped GM6020 angle to the fixed mechanical-relative frame.
     * Wrap after subtraction keeps the physical-right direction negative and
     * continuous when the absolute display jumps from -180 to +179 deg. */
    const float encoder_absolute_deg = Wrap_Deg(Yaw_Motor.Get_Now_Angle_Deg());
    return Wrap_Deg(encoder_absolute_deg - Small_Yaw_Encoder_Center_Deg);
}

float Class_Gimbal::Get_Pitch_Encoder_Feedback_Deg() const
{
    return Wrap_Deg(Pitch_Motor.Get_Encoder_Pos_Deg() - PITCH_ENCODER_ZERO_DEG);
}

float Class_Gimbal::Get_Imu_Yaw_Rel_Deg() const
{
#if USER_TASK_ENABLE_DM_IMU
    if (Yaw_Imu_Source == Imu_Source_DM && DM_IMU_Device != nullptr)
    {
        return Wrap_Deg(USER_TASK_YAW_DM_IMU_SIGN * (DM_IMU_Device->Get_Yaw() - IMU_Yaw_Zero));
    }
#endif
#if USER_TASK_ENABLE_BOARD_IMU
    if (Yaw_Imu_Source == Imu_Source_Board && Board_IMU_Device != nullptr)
    {
        return Wrap_Deg(Board_IMU_Device->Get_Control_Yaw_Filtered_Deg() - IMU_Yaw_Zero);
    }
#endif
    return Get_Yaw_Encoder_Feedback_Deg();
}

float Class_Gimbal::Get_Pitch_Imu_Raw_Deg() const
{
#if USER_TASK_ENABLE_DM_IMU
    if (Pitch_Imu_Source == Imu_Source_DM && DM_IMU_Device != nullptr)
    {
        return DM_IMU_Device->Get_Pitch();
    }
#endif
#if USER_TASK_ENABLE_BOARD_IMU
    if (Pitch_Imu_Source == Imu_Source_Board && Board_IMU_Device != nullptr)
    {
        const float pitch = Board_IMU_Device->Get_Control_Pitch_Filtered_Deg();
        return Gimbal_Is_Finite(pitch) ? pitch : Get_Pitch_Encoder_Feedback_Deg();
    }
#endif
    return 0.0f;
}

float Class_Gimbal::Get_Pitch_Imu_Rate_Raw_Dps() const
{
#if USER_TASK_ENABLE_BOARD_IMU
    if (Pitch_Imu_Source == Imu_Source_Board && Board_IMU_Device != nullptr)
    {
        /* 当前 Board_IMU 的 Pitch 姿态由 Gyro[1] 积分得到，
         * 因此 PITCH 的速度反馈也优先使用同一轴角速度，保持角度/速度同源。
         */
        const float rate = BOARD_IMU_PITCH_RATE_SIGN * Board_IMU_Device->Get_Kalman_Gyro_Y_Dps();
        return Gimbal_Is_Finite(rate) ? rate : 0.0f;
    }
#endif
    return 0.0f;
}

float Class_Gimbal::Get_Imu_Pitch_Rel_Deg() const
{
#if USER_TASK_ENABLE_DM_IMU
    if (Pitch_Imu_Source == Imu_Source_DM && DM_IMU_Device != nullptr)
    {
        Struct_Board_IMU_Pitch_Map_Config cfg;
        cfg.map_enable = (USER_TASK_PITCH_DM_IMU_MAP_ENABLE != 0);
        cfg.raw_min_deg = USER_TASK_PITCH_DM_IMU_RAW_MIN_DEG;
        cfg.raw_zero_deg = USER_TASK_PITCH_DM_IMU_RAW_ZERO_DEG;
        cfg.raw_max_deg = USER_TASK_PITCH_DM_IMU_RAW_MAX_DEG;
        cfg.feedback_min_deg = Gimbal_Tune::PITCH_FEEDBACK_MIN_DEG;
        cfg.feedback_zero_deg = Gimbal_Tune::PITCH_CONTROL_ZERO_DEG;
        cfg.feedback_max_deg = Gimbal_Tune::PITCH_FEEDBACK_MAX_DEG;
        cfg.fallback_zero_deg = IMU_Pitch_Zero;
        cfg.sanity_min_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MIN_DEG;
        cfg.sanity_max_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MAX_DEG;
        if (Board_IMU_Device != nullptr)
        {
            return Board_IMU_Device->Map_Pitch_To_Feedback(cfg, DM_IMU_Device->Get_Pitch());
        }
        return Gimbal_Tune::PITCH_CONTROL_ZERO_DEG + USER_TASK_PITCH_DM_IMU_SIGN * (DM_IMU_Device->Get_Pitch() - IMU_Pitch_Zero);
    }
#endif
#if USER_TASK_ENABLE_BOARD_IMU
    if (Pitch_Imu_Source == Imu_Source_Board && Board_IMU_Device != nullptr)
    {
        Struct_Board_IMU_Pitch_Map_Config cfg;
        cfg.map_enable = (USER_TASK_PITCH_BOARD_IMU_MAP_ENABLE != 0);
        cfg.raw_min_deg = USER_TASK_PITCH_BOARD_IMU_RAW_MIN_DEG;
        cfg.raw_zero_deg = USER_TASK_PITCH_BOARD_IMU_RAW_ZERO_DEG;
        cfg.raw_max_deg = USER_TASK_PITCH_BOARD_IMU_RAW_MAX_DEG;
        cfg.feedback_min_deg = Gimbal_Tune::PITCH_FEEDBACK_MIN_DEG;
        cfg.feedback_zero_deg = Gimbal_Tune::PITCH_CONTROL_ZERO_DEG;
        cfg.feedback_max_deg = Gimbal_Tune::PITCH_FEEDBACK_MAX_DEG;
        cfg.fallback_zero_deg = 0.0f;
        cfg.sanity_min_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MIN_DEG;
        cfg.sanity_max_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MAX_DEG;
        const float pitch_raw = Board_IMU_Device->Get_Control_Pitch_Filtered_Deg();
        if (!Gimbal_Is_Finite(pitch_raw))
        {
            return Get_Pitch_Encoder_Feedback_Deg();
        }
        const float pitch_fb = Board_IMU_Device->Map_Pitch_To_Feedback(cfg, pitch_raw);
        return Gimbal_Is_Finite(pitch_fb) ? pitch_fb : Get_Pitch_Encoder_Feedback_Deg();
    }
#endif
    return Get_Pitch_Encoder_Feedback_Deg();
}

void Class_Gimbal::Capture_Imu_Zero()
{
#if USER_TASK_ENABLE_DM_IMU
    if (Yaw_Imu_Source == Imu_Source_DM && DM_IMU_Device != nullptr)
    {
        IMU_Yaw_Zero = DM_IMU_Device->Get_Yaw();
    }
    else
#endif
#if USER_TASK_ENABLE_BOARD_IMU
    if (Yaw_Imu_Source == Imu_Source_Board && Board_IMU_Device != nullptr)
    {
        IMU_Yaw_Zero = Board_IMU_Device->Get_Control_Yaw_Filtered_Deg();
    }
    else
#endif
    {
        IMU_Yaw_Zero = 0.0f;
    }

#if USER_TASK_ENABLE_DM_IMU
    if (Pitch_Imu_Source == Imu_Source_DM && DM_IMU_Device != nullptr)
    {
        IMU_Pitch_Zero = DM_IMU_Device->Get_Pitch();
    }
    else
#endif
#if USER_TASK_ENABLE_BOARD_IMU
    if (Pitch_Imu_Source == Imu_Source_Board && Board_IMU_Device != nullptr)
    {
        /* BOARD_IMU 模式采用 MEKF pitch 的绝对控制坐标：IMU pitch=0 即 PITCH 控制零点。
         * 因此不再把“切换瞬间的当前姿态”捕获为零点。
         */
        IMU_Pitch_Zero = 0.0f;
    }
    else
#endif
    {
        IMU_Pitch_Zero = 0.0f;
    }
}

bool Class_Gimbal::Is_Home_Reached(float yaw_deg, float pitch_deg) const
{
    const bool yaw_home_ok = (!GIMBAL_YAW_LOCAL_ENABLED) ||
                             (std::fabs(yaw_deg - YAW_HOME_ENCODER_DEG) <= HOME_YAW_TOLERANCE_DEG);
    const bool pitch_home_ok = (std::fabs(pitch_deg - PITCH_HOME_ENCODER_DEG) <= HOME_PITCH_TOLERANCE_DEG);
    return yaw_home_ok && pitch_home_ok;
}

void Class_Gimbal::Sync_Target_To_Feedback()
{
    float yaw_fb = Get_Yaw_Feedback_Deg();
    float pitch_fb = Get_Pitch_Feedback_Deg();
    if (!Gimbal_Is_Finite(yaw_fb)) yaw_fb = 0.0f;
    if (!Gimbal_Is_Finite(pitch_fb)) pitch_fb = Get_Pitch_Encoder_Feedback_Deg();
    /* [Small-yaw startup safety 2026-08-01]
     * Do not synchronize a live target from the default pre-CAN angle. If the
     * 0x205 feedback is not ready, keep a neutral target and let the first-valid
     * feedback gate perform the real bumpless synchronization. */
    Target_Yaw = ((!GIMBAL_YAW_LOCAL_ENABLED) || Is_Yaw_Feedback_Ready()) ?
                 Clamp_Float(yaw_fb, YAW_MIN_DEG, YAW_MAX_DEG) : YAW_HOME_ENCODER_DEG;
    Target_Pitch = Clamp_Float(pitch_fb, PITCH_MIN_DEG, PITCH_MAX_DEG);
}

void Class_Gimbal::Set_Imu_Source(Enum_Imu_Source imu_source)
{
    const bool pitch_imu_was_active = Use_Pitch_Imu_Control;
    Yaw_Imu_Source = imu_source;
    Pitch_Imu_Source = imu_source;
    Active_Imu_Source = imu_source;
    Capture_Imu_Zero();
    Refresh_Imu_Control_State();
    if (!Standby_Mode && !Homing_Active && (Use_Pitch_Imu_Control || pitch_imu_was_active))
    {
        Sync_Pitch_Control_To_Feedback();
    }
}

void Class_Gimbal::Set_Imu_Feedback_Enable(bool enable)
{
    const bool pitch_imu_was_active = Use_Pitch_Imu_Control;
    Yaw_Imu_Feedback_Enabled = enable;
    Pitch_Imu_Feedback_Enabled = enable;
    Imu_Feedback_Enabled = enable;
    Refresh_Imu_Control_State();
    if (!Standby_Mode && !Homing_Active && (Use_Pitch_Imu_Control || pitch_imu_was_active))
    {
        Sync_Pitch_Control_To_Feedback();
    }
}

void Class_Gimbal::Set_Yaw_Imu_Source(Enum_Imu_Source imu_source)
{
    Yaw_Imu_Source = imu_source;
    Capture_Imu_Zero();
    Refresh_Imu_Control_State();
}

void Class_Gimbal::Set_Pitch_Imu_Source(Enum_Imu_Source imu_source)
{
    const bool pitch_imu_was_active = Use_Pitch_Imu_Control;
    Pitch_Imu_Source = imu_source;
    Active_Imu_Source = imu_source; /* 兼容旧接口，优先镜像到 PITCH 侧 */
    Capture_Imu_Zero();
    Refresh_Imu_Control_State();
    if (!Standby_Mode && !Homing_Active && (Use_Pitch_Imu_Control || pitch_imu_was_active))
    {
        Sync_Pitch_Control_To_Feedback();
    }
}

void Class_Gimbal::Set_Yaw_Imu_Feedback_Enable(bool enable)
{
    Yaw_Imu_Feedback_Enabled = enable;
    Refresh_Imu_Control_State();
}

void Class_Gimbal::Set_Pitch_Imu_Feedback_Enable(bool enable)
{
    const bool pitch_imu_was_active = Use_Pitch_Imu_Control;
    Pitch_Imu_Feedback_Enabled = enable;
    Imu_Feedback_Enabled = enable || Yaw_Imu_Feedback_Enabled;
    Refresh_Imu_Control_State();
    if (!Standby_Mode && !Homing_Active && (Use_Pitch_Imu_Control || pitch_imu_was_active))
    {
        Sync_Pitch_Control_To_Feedback();
    }
}

void Class_Gimbal::Init(CAN_HandleTypeDef *hcan_yaw, CAN_HandleTypeDef *hcan_pitch, Class_DM_IMU *dm_imu, Class_Board_IMU *board_imu)
{
    CAN_Yaw = hcan_yaw;
    CAN_Pitch = hcan_pitch;
    DM_IMU_Device = dm_imu;
    Board_IMU_Device = board_imu;

    Yaw_Motor.Init(hcan_yaw, Motor_DJI_ID_0x205);
    Pitch_Motor.Init(hcan_pitch, 1U);
    Pitch_Motor.Init_Control(GIMBAL_DT);

    /* [Small-YAW STA 2026-11-26] 正常闭环 STA 配置。
     * 输出限幅/斜率直接沿用 P-P 的 15000raw / 4000raw per 2ms，避免两套限幅漂移。
     * 限位回收、待机、编译回退仍走下面初始化的两级 P-P。 */
    static_assert(!Gimbal_Tune::YAW_USE_LINEAR_STA ||
                      Gimbal_Tune::YAW_STA_CORRECTION_MAX_RAW + Gimbal_Tune::YAW_STA_Z_MAX_RAW <=
                          YAW_CURRENT_LIMIT_RAW_DM,
                  "Small-yaw STA correction+z must stay inside the normal current limit");
    LinearSTAConfig yaw_sta;
    yaw_sta.lambda = Gimbal_Tune::YAW_STA_LAMBDA;
    yaw_sta.k1 = Gimbal_Tune::YAW_STA_K1;
    yaw_sta.k2 = Gimbal_Tune::YAW_STA_K2;
    yaw_sta.boundary = Gimbal_Tune::YAW_STA_BOUNDARY_DPS;
    yaw_sta.target_rate_limit = Gimbal_Tune::YAW_STA_TARGET_RATE_LIMIT_DPS;
    yaw_sta.compensation_limit = Gimbal_Tune::YAW_STA_Z_MAX_RAW;
    yaw_sta.correction_limit = Gimbal_Tune::YAW_STA_CORRECTION_MAX_RAW;
    yaw_sta.output_limit = YAW_CURRENT_LIMIT_RAW_DM;
    yaw_sta.output_slew = YAW_CURRENT_SLEW_RAW_PER_CYCLE_DM / GIMBAL_DT;
    Yaw_Motor.Init_Control(yaw_sta);
    Debug_Yaw_STA_Snapshot = {};

    // YAW 6020 本板闭环：移植 dm_hc02 的“角度环输出速度、速度环输出电流”结构。
    PID_Yaw_Out.Init(YAW_ANGLE_KP_DM, 0.0f, 0.0f, 0.0f, 0.0f,
                     YAW_ANGLE_OUT_MAX_DPS_DM, GIMBAL_DT, 0.0f);
    PID_Yaw_In.Init(YAW_SPEED_KP_DM, 0.0f, 0.0f, 0.0f, 0.0f,
                    YAW_CURRENT_LIMIT_RAW_DM, GIMBAL_DT, YAW_SPEED_DEADBAND_DPS_DM);
    Yaw_Current_Filter.Init(0.28f, 0.0f);
    Last_Yaw_Output_Current = 0.0f;

#if USER_TASK_ENABLE_BOARD_IMU
    if (Board_IMU_Device != nullptr)
    {
        Board_IMU_Device->Update_Control_Filter(0.0f);
    }
#endif

    /* [Small-yaw mechanical zero 2026-08-01]
     * Fixed the startup-zero bug: Init runs before the first 0x205 frame, so a
     * power-on angle capture was removed; the const member keeps the measured
     * mechanical center from construction onward. */
    Yaw_Imu_Source = static_cast<Enum_Imu_Source>(USER_TASK_GIMBAL_YAW_IMU_SOURCE_DEFAULT);
    Pitch_Imu_Source = static_cast<Enum_Imu_Source>(USER_TASK_GIMBAL_PITCH_IMU_SOURCE_DEFAULT);
    Active_Imu_Source = Pitch_Imu_Source;
    Yaw_Imu_Feedback_Enabled = (USER_TASK_ENABLE_GIMBAL_YAW_IMU_FEEDBACK != 0);
    Pitch_Imu_Feedback_Enabled = (USER_TASK_ENABLE_GIMBAL_PITCH_IMU_FEEDBACK != 0);
    Imu_Feedback_Enabled = Yaw_Imu_Feedback_Enabled || Pitch_Imu_Feedback_Enabled;
    Capture_Imu_Zero();
    Use_Imu_Control = false;
    Use_Yaw_Imu_Control = false;
    Use_Pitch_Imu_Control = false;
    Homing_Active = false;
    /* [Small-yaw startup safety 2026-08-01]
     * Require a real feedback-edge synchronization before local current output. */
    Small_Yaw_Control_Synchronized = false;
    /* [双YAW小目标接管初始化 2026-08-02]
     * 新增：上电时请求、同步序号和输出许可全部清零，禁止继承任何旧RAM目标。 */
    Dual_Yaw_Target_Override_Enable = false;
    Dual_Yaw_Target_Request_Valid = false;
    Dual_Yaw_Target_Override_Armed = false;
    Dual_Yaw_Target_Resync_Pending = false;
    Small_Yaw_Output_Allowed = false;
    Dual_Yaw_Target_Override_Block_Reason = 1U;
    Dual_Yaw_Target_Request_Deg = 0.0f;
    Dual_Yaw_Target_Applied_Deg = 0.0f;
    Dual_Yaw_Target_Rate_Request_Dps = 0.0f;
    Dual_Yaw_Target_Rate_Applied_Dps = 0.0f;
    Dual_Yaw_Target_Resync_Seq = 0U;
    Dual_Yaw_Target_Ack_Seq = 0U;
    Dual_Yaw_Target_Takeover_Count = 0U;
    Dual_Yaw_Target_Rebase_Count = 0U;
    Dual_Yaw_Target_Override_Armed_Last = false;
    /* [Small-yaw out-of-range recovery 2026-08-01]
     * Initialize recovery supervision explicitly so a power-on image can never
     * inherit an active move, stale timer or latched fault state. */
    Small_Yaw_Recovery_Active = false;
    Small_Yaw_Recovery_Fault = false;
    Small_Yaw_Recovery_Fault_Code = Gimbal_Tune::SMALL_YAW_RECOVERY_FAULT_NONE;
    Small_Yaw_Recovery_Target_Deg = 0.0f;
    Small_Yaw_Recovery_Start_Abs_Deg = 0.0f;
    Small_Yaw_Recovery_Progress_Deg = 0.0f;
    Small_Yaw_Recovery_Best_Abs_Deg = 0.0f;
    Small_Yaw_Recovery_Checkpoint_Abs_Deg = 0.0f;
    Small_Yaw_Recovery_Start_Tick = 0U;
    Small_Yaw_Recovery_Last_Check_Tick = 0U;
    Small_Yaw_Recovery_Age_Ms = 0U;
    Sync_Target_To_Feedback();
    Output_Yaw_For_PC = Target_Yaw;
    Output_Pitch_For_PC = Target_Pitch;
    Last_Pitch_Feedback = Target_Pitch;
    Pitch_Current_Command = 0.0f;
    Pitch_Gravity_Torque = 0.0f;
    Standby_Mode = true;
    Pitch_Soft_Home_Active = false;
    Exit_Standby_Tick = HAL_GetTick();
    Home_Stable_Tick = 0U;
    Control_Unlock = false;
}

void Class_Gimbal::Set_Dual_Yaw_Small_Target_Request(bool ownership_enable,
                                                      bool request_valid,
                                                      float target_deg,
                                                      uint32_t resync_seq,
                                                      float relative_rate_ff_dps)
{
    /* [双YAW请求缓存与无扰握手 2026-08-02]
     * 新增：所有权与有效位分离。请求失效时仍由双YAW占有YAW目标，避免悄悄退回旧手动/自瞄积分。
     * 新同步序号到达时撤销Armed并强制现有小YAW状态机完成一次当前角同步和零电流周期。 */
    const bool ownership_changed = (Dual_Yaw_Target_Override_Enable != ownership_enable);
    const bool finite_request = Yaw_Trapezoid::Finite(target_deg) && Yaw_Trapezoid::Finite(relative_rate_ff_dps);
    const bool new_resync_request = ownership_enable && request_valid && finite_request &&
                                    (resync_seq != Dual_Yaw_Target_Resync_Seq);

    Dual_Yaw_Target_Override_Enable = ownership_enable;
    Dual_Yaw_Target_Request_Valid = ownership_enable && request_valid && finite_request;
    Dual_Yaw_Target_Request_Deg = finite_request ?
        Clamp_Float(target_deg, YAW_MIN_DEG, YAW_MAX_DEG) : 0.0f;
    Dual_Yaw_Target_Rate_Request_Dps = Dual_Yaw_Target_Request_Valid ?
        Clamp_Float(relative_rate_ff_dps, -YAW_ANGLE_OUT_MAX_DPS_DM, YAW_ANGLE_OUT_MAX_DPS_DM) : 0.0f;

    if (!ownership_enable)
    {
        Dual_Yaw_Target_Override_Armed = false;
        Dual_Yaw_Target_Resync_Pending = false;
        Dual_Yaw_Target_Override_Block_Reason = 1U;
        if (ownership_changed)
        {
            Small_Yaw_Control_Synchronized = false;
        }
        return;
    }

    if (ownership_changed)
    {
        Small_Yaw_Control_Synchronized = false;
        Dual_Yaw_Target_Override_Armed = false;
    }

    if (new_resync_request)
    {
        Dual_Yaw_Target_Resync_Seq = resync_seq;
        Dual_Yaw_Target_Resync_Pending = true;
        Dual_Yaw_Target_Override_Armed = false;
        Small_Yaw_Control_Synchronized = false;
        Dual_Yaw_Target_Override_Block_Reason = 3U;
        ++Dual_Yaw_Target_Rebase_Count;
    }
    else if (!Dual_Yaw_Target_Request_Valid)
    {
        Dual_Yaw_Target_Override_Armed = false;
        Dual_Yaw_Target_Override_Block_Reason = 2U;
    }
}

void Class_Gimbal::Set_Standby_Mode(bool standby_mode)
{
    if (Standby_Mode == standby_mode) return;

    Standby_Mode = standby_mode;
    Dual_Yaw_Target_Rate_Request_Dps = 0.0f;
    Dual_Yaw_Target_Rate_Applied_Dps = 0.0f;
    PID_Yaw_Out.Reset();
    PID_Yaw_In.Reset();
    /* [Small-YAW STA 2026-11-26] 待机边沿同时清 STA，避免下次退出待机沿用旧 z 或旧斜率基准。 */
    Yaw_Motor.Reset_Control();
    Pitch_Motor.Reset_Control();
    Debug_Yaw_STA_Snapshot = {};
    Pitch_Current_Command = 0.0f;
    Pitch_Gravity_Torque = 0.0f;
    Debug_Yaw_Current_Command = 0.0f;
    Last_Yaw_Output_Current = 0.0f;
    Yaw_Current_Filter.Set_Now(0.0f);
    Yaw_Current_Filter.TIM_Calculate_PeriodElapsedCallback();
    /* [Small-yaw standby safety 2026-08-01]
     * Every standby edge invalidates the old target. The first valid normal
     * cycle will resynchronize and deliberately hold zero current for one tick. */
    Small_Yaw_Control_Synchronized = false;
    /* [双YAW待机边沿撤销输出许可 2026-08-02]
     * 修正注释：待机边沿撤销Armed和输出许可，但保留双YAW目标所有权以阻止旧目标源回退；
     * 下一次退出待机必须使用新的同步序号重建目标。 */
    Dual_Yaw_Target_Override_Armed = false;
    Dual_Yaw_Target_Resync_Pending = false;
    Small_Yaw_Output_Allowed = false;
    Dual_Yaw_Target_Rate_Applied_Dps = 0.0f;

    if (Standby_Mode)
    {
        /* [Small-yaw out-of-range recovery 2026-08-01]
         * Entering standby aborts motion and clears the fault latch. A new
         * recovery attempt therefore requires an explicit standby->enable edge. */
        Small_Yaw_Recovery_Active = false;
        Small_Yaw_Recovery_Fault = false;
        Small_Yaw_Recovery_Fault_Code = Gimbal_Tune::SMALL_YAW_RECOVERY_FAULT_NONE;
        Small_Yaw_Recovery_Target_Deg = 0.0f;
        Small_Yaw_Recovery_Start_Abs_Deg = 0.0f;
        Small_Yaw_Recovery_Progress_Deg = 0.0f;
        Small_Yaw_Recovery_Best_Abs_Deg = 0.0f;
        Small_Yaw_Recovery_Checkpoint_Abs_Deg = 0.0f;
        Small_Yaw_Recovery_Start_Tick = 0U;
        Small_Yaw_Recovery_Last_Check_Tick = 0U;
        Small_Yaw_Recovery_Age_Ms = 0U;
        Control_Unlock = false;
        Homing_Active = false;
        Use_Imu_Control = false;
        Use_Yaw_Imu_Control = false;
        Use_Pitch_Imu_Control = false;
        Debug_Pitch_Feedback_Source = (Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None)) ? static_cast<float>(Pitch_Imu_Source) : 0.0f;
        Home_Stable_Tick = 0U;
        Sync_Target_To_Feedback();
        Pitch_Motor.Set_Target_Current(0.0f);
        Yaw_Motor.Set_Target_Current(0.0f);
    }
    else
    {
        /*
         * 先同步到当前反馈，再开放控制。
         * 这样可以避免退出待机时因旧目标残留/机械被手动搬动，
         * 一上电就从巨大角度误差起振。
         */
        Exit_Standby_Tick = HAL_GetTick();
        Home_Stable_Tick = 0U;
        Use_Imu_Control = false;
        Use_Yaw_Imu_Control = false;
        Use_Pitch_Imu_Control = false;
        Homing_Active = false;
        Pitch_Soft_Home_Active = false;
        Refresh_Imu_Control_State();
        Sync_Target_To_Feedback();
        Last_Pitch_Feedback = Get_Pitch_Feedback_Deg();
        Control_Unlock = false;
    }
}

void Class_Gimbal::Reset_Pitch_Soft_Home()
{
    Pitch_Soft_Home_Active = false;
    Target_Pitch = Clamp_Float(Get_Pitch_Feedback_Deg(), PITCH_MIN_DEG, PITCH_MAX_DEG);
}

void Class_Gimbal::Start_Pitch_Soft_Home()
{
    Pitch_Soft_Home_Active = true;
}

float Class_Gimbal::Get_Yaw_Feedback_Deg() const
{
    /* YAW 轴按自身模式独立选择反馈源：
     * - Use_Yaw_Imu_Control = false 时，强制使用编码器反馈；
     * - Use_Yaw_Imu_Control = true  时，只对 YAW 轴切到对应 IMU 反馈。
     */
    if (Use_Yaw_Imu_Control && Is_Yaw_Imu_Ready())
    {
        return Clamp_Float(Get_Imu_Yaw_Rel_Deg(), YAW_MIN_DEG, YAW_MAX_DEG);
    }
    return Get_Yaw_Encoder_Feedback_Deg();
}

float Class_Gimbal::Get_Yaw_Feedback_Dps() const
{
    // 参考 dm_hc02：有可用 IMU 时，YAW 速度环优先使用 IMU yaw_rate 抗扰；否则回退 6020 电机速度。
#if USER_TASK_ENABLE_BOARD_IMU
    if (Use_Yaw_Imu_Control &&
        (Yaw_Imu_Source == Imu_Source_Board) &&
        (Board_IMU_Device != nullptr) &&
        Is_Yaw_Imu_Ready())
    {
        return USER_TASK_YAW_BOARD_IMU_RATE_SIGN * Board_IMU_Device->Get_Kalman_Gyro_Z_Dps();
    }
#endif
    return Yaw_Motor.Get_Filter_Omega();
}

float Class_Gimbal::Get_Pitch_Feedback_Deg() const
{
    /* PITCH 只要选择 DM_IMU / BOARD_IMU 反馈，就绝不再回退机械编码器。
     * 编码器只保留为 Debug_Pitch_Encoder_Deg 和电机在线检测。
     * 若 BOARD_IMU 尚未 ready，这里仍显示 IMU 当前角度，控制输出由 Is_Feedback_Ready() 决定是否解锁。
     */
    const bool pitch_imu_selected = Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None);
    if (pitch_imu_selected)
    {
        return Clamp_Float(Get_Imu_Pitch_Rel_Deg(),
                           PITCH_FEEDBACK_CLAMP_MIN_DEG_LOCAL,
                           PITCH_FEEDBACK_CLAMP_MAX_DEG_LOCAL);
    }
    return Get_Pitch_Encoder_Feedback_Deg();
}

float Class_Gimbal::Get_Pitch_Feedback_Dps()
{
    const bool pitch_imu_selected = Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None);
    const float now_pitch = Get_Pitch_Feedback_Deg();
    const float diff_speed = (now_pitch - Last_Pitch_Feedback) / GIMBAL_DT;
    Last_Pitch_Feedback = now_pitch;

    if (pitch_imu_selected)
    {
#if USER_TASK_ENABLE_BOARD_IMU
        if (Pitch_Imu_Source == Imu_Source_Board && Board_IMU_Device != nullptr)
        {
            Struct_Board_IMU_Pitch_Map_Config cfg;
            cfg.map_enable = (USER_TASK_PITCH_BOARD_IMU_MAP_ENABLE != 0);
            cfg.raw_min_deg = USER_TASK_PITCH_BOARD_IMU_RAW_MIN_DEG;
            cfg.raw_zero_deg = USER_TASK_PITCH_BOARD_IMU_RAW_ZERO_DEG;
            cfg.raw_max_deg = USER_TASK_PITCH_BOARD_IMU_RAW_MAX_DEG;
            cfg.feedback_min_deg = Gimbal_Tune::PITCH_FEEDBACK_MIN_DEG;
            cfg.feedback_zero_deg = Gimbal_Tune::PITCH_CONTROL_ZERO_DEG;
            cfg.feedback_max_deg = Gimbal_Tune::PITCH_FEEDBACK_MAX_DEG;
            cfg.fallback_zero_deg = 0.0f;
            cfg.sanity_min_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MIN_DEG;
            cfg.sanity_max_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MAX_DEG;
            const float imu_rate = Board_IMU_Device->Map_Pitch_Rate_To_Feedback(cfg,
                                                                               Board_IMU_Device->Get_Control_Pitch_Filtered_Deg(),
                                                                               Board_IMU_Device->Get_Control_Pitch_Rate_Filtered_Dps());
            Debug_Pitch_Imu_Rate_Dps = Gimbal_Is_Finite(imu_rate) ? imu_rate : 0.0f;
            return Debug_Pitch_Imu_Rate_Dps;
        }
#endif
        /* DM_IMU 当前没有独立角速度接口时，使用同源 IMU 角度差分，不回退编码器速度。 */
        Debug_Pitch_Imu_Rate_Dps = Gimbal_Is_Finite(diff_speed) ? diff_speed : 0.0f;
        return Debug_Pitch_Imu_Rate_Dps;
    }

    float raw_speed = Pitch_Motor.Get_Encoder_Vel_Dps();
    if ((HAL_GetTick() - Pitch_Motor.Get_Last_Rx_Tick()) > GIMBAL_FEEDBACK_TIMEOUT_MS ||
        std::fabs(raw_speed) > 900.0f)
    {
        raw_speed = diff_speed;
    }
    Debug_Pitch_Imu_Rate_Dps = 0.0f;
    return raw_speed;
}

void Class_Gimbal::Update_Target_From_Input()
{
    if (Standby_Mode || Homing_Active) return;

    /* [双YAW目标唯一写入者 2026-08-02]
     * 修改：双YAW一旦取得YAW目标所有权，统一屏蔽本函数内全部五处旧手动/鼠标/自瞄YAW写入。
     * 这里只抑制YAW，PITCH的零位保持、自瞄和手动目标逻辑仍按原顺序执行。 */
    const bool allow_legacy_yaw_target = !Dual_Yaw_Target_Override_Enable;

    if (Pitch_Force_Zero_Hold)
    {
        /* 调试模式：仅保持俯仰轴回零，不响应外部俯仰输入。 */
        Target_Pitch = PITCH_CONTROL_ZERO_DEG_LOCAL;

        const float manual_yaw = Apply_Deadband(Manual_Yaw_Input, 0.10f);
        const float mouse_yaw = static_cast<float>(Mouse_X) * YAW_MOUSE_GAIN;
        if (GIMBAL_YAW_LOCAL_ENABLED && allow_legacy_yaw_target)
        {
            const float yaw_target = Clamp_Float(Target_Yaw + manual_yaw * YAW_MANUAL_STEP_DEG + mouse_yaw, YAW_MIN_DEG, YAW_MAX_DEG);
            Target_Yaw = Move_Towards(Target_Yaw, yaw_target, YAW_TARGET_STEP_MAX);
        }
        return;
    }

    if (AutoAim_Enable && AutoAim_Received)
    {
        if (GIMBAL_YAW_LOCAL_ENABLED && allow_legacy_yaw_target)
        {
            const float autoaim_yaw = Clamp_Float(AutoAim_Yaw, YAW_MIN_DEG, YAW_MAX_DEG);
            Target_Yaw = Move_Towards(Target_Yaw, autoaim_yaw, AUTOAIM_YAW_STEP_MAX);
        }
        const float autoaim_pitch = Clamp_Float(AutoAim_Pitch, PITCH_MIN_DEG, PITCH_MAX_DEG);
        Target_Pitch = Move_Towards(Target_Pitch, autoaim_pitch, AUTOAIM_PITCH_STEP_MAX);
        return;
    }

    if (Cruise_Pitch_Enable)
    {
        /* [巡航Pitch摆动 2026-11-26] 自瞄分支在前；每2ms按USER_TASK_CRUISE_PITCH_RATE_DPS
         * 在0deg~-21deg之间往返。进入扫描时若目标还在区间外（例如抬头），
         * 先按同一速率收回区间，不允许单周期跳到端点。 */
        Target_Pitch = Cruise_Motion::Advance_Sweep(Target_Pitch, Cruise_Pitch_Direction,
            USER_TASK_CRUISE_PITCH_RATE_DPS, GIMBAL_DT,
            USER_TASK_CRUISE_PITCH_BOTTOM_DEG, USER_TASK_CRUISE_PITCH_TOP_DEG);
        return;
    }

    const float manual_yaw = Apply_Deadband(Manual_Yaw_Input, 0.10f);
    const float manual_pitch = Apply_Deadband(Manual_Pitch_Input, 0.10f);
    const float mouse_yaw = static_cast<float>(Mouse_X) * YAW_MOUSE_GAIN;

    float pitch_target = Target_Pitch;

    if (Key_Mode_Enable)
    {
        /* S档键鼠模式：PITCH 不再由 VT13 右摇杆绝对映射，而由鼠标Y作为主输入增量控制。
         * 鼠标方向按实机要求换反：不再使用 -Mouse_Y，避免 PITCH 键鼠方向反。
         */
        if (std::fabs(static_cast<float>(Mouse_Y)) > PITCH_KEY_MOUSE_DEADBAND_COUNT)
        {
            const float mouse_pitch_step = Clamp_Float(static_cast<float>(Mouse_Y) * PITCH_KEY_MOUSE_PER_COUNT_DEG,
                                                       -PITCH_KEY_MOUSE_STEP_MAX_DEG,
                                                        PITCH_KEY_MOUSE_STEP_MAX_DEG);
            pitch_target = Clamp_Float(Target_Pitch + mouse_pitch_step, PITCH_MIN_DEG, PITCH_MAX_DEG);
        }

        if (GIMBAL_YAW_LOCAL_ENABLED && allow_legacy_yaw_target)
        {
            const float yaw_target = Clamp_Float(Target_Yaw + mouse_yaw, YAW_MIN_DEG, YAW_MAX_DEG);
            Target_Yaw = Move_Towards(Target_Yaw, yaw_target, YAW_TARGET_STEP_MAX);
        }

        Target_Pitch = Move_Towards(Target_Pitch, pitch_target, PITCH_TARGET_STEP_FINE);
        Target_Pitch = Clamp_Float(Target_Pitch, PITCH_MIN_DEG, PITCH_MAX_DEG);
        return;
    }

#if USER_GIMBAL_PITCH_INPUT_MODE == USER_GIMBAL_PITCH_INPUT_MODE_ABSOLUTE
    /*
     * v15 绝对映射：去掉“中位硬吸附/档位”。
     * 1) Manual_Pitch_Input 先经 Apply_Deadband 归一化到 -1~1；
     * 2) -1 / 0 / +1 分别对应 PITCH_MIN_DEG / PITCH_CONTROL_ZERO_DEG / PITCH_MAX_DEG；
     * 3) 不再使用 PITCH_ABS_ZERO_SNAP 将中位附近强制吸附到零点；
     * 4) 目标仍用 Move_Towards 限速，保证输入连续且不过冲。
     */
    const float manual_pitch_abs = manual_pitch;
    if (manual_pitch_abs >= 0.0f)
    {
        pitch_target = PITCH_CONTROL_ZERO_DEG_LOCAL + manual_pitch_abs * (PITCH_MAX_DEG - PITCH_CONTROL_ZERO_DEG_LOCAL);
    }
    else
    {
        pitch_target = PITCH_CONTROL_ZERO_DEG_LOCAL + manual_pitch_abs * (PITCH_CONTROL_ZERO_DEG_LOCAL - PITCH_MIN_DEG);
    }

    /* 鼠标只在 VT13 完全回中时作为小范围微调，不改变 VT13 的连续映射关系。 */
    if ((std::fabs(manual_pitch_abs) < 1e-5f) && (std::abs(Mouse_Y) > 2))
    {
        const float mouse_pitch = static_cast<float>(Mouse_Y) * PITCH_MOUSE_GAIN;
        const float pitch_trim = Clamp_Float(-mouse_pitch * PITCH_MANUAL_STEP_DEG,
                                             -PITCH_ABS_MOUSE_TRIM_MAX_DEG,
                                              PITCH_ABS_MOUSE_TRIM_MAX_DEG);
        pitch_target += pitch_trim;
    }

    pitch_target = Clamp_Float(pitch_target, PITCH_MIN_DEG, PITCH_MAX_DEG);

    if (GIMBAL_YAW_LOCAL_ENABLED && allow_legacy_yaw_target)
    {
        const float yaw_target = Clamp_Float(Target_Yaw + manual_yaw * YAW_MANUAL_STEP_DEG + mouse_yaw, YAW_MIN_DEG, YAW_MAX_DEG);
        Target_Yaw = Move_Towards(Target_Yaw, yaw_target, YAW_TARGET_STEP_MAX);
    }
    /* 绝对映射保持端点对应，但目标角用斜坡推进，避免摇杆快速变化时目标一帧跳很大。 */
    Target_Pitch = Move_Towards(Target_Pitch, pitch_target, PITCH_TARGET_STEP_MAX);
#else
    const float manual_pitch_shaped = Shape_Expo(manual_pitch, PITCH_VT13_EXPO);

    /*
     * 增量式：
     * 1) 摇杆决定目标角增量；
     * 2) 中位保持当前目标；
     * 3) 始终受上下限位约束。
     */
    if (std::fabs(manual_pitch_shaped) > 1e-5f)
    {
        const float delta_deg = manual_pitch_shaped * PITCH_INC_PER_CYCLE_DEG;
        pitch_target = Clamp_Float(Target_Pitch + delta_deg, PITCH_MIN_DEG, PITCH_MAX_DEG);
    }
    else if (std::abs(Mouse_Y) > 2)
    {
        pitch_target = Clamp_Float(Target_Pitch - static_cast<float>(Mouse_Y) * PITCH_INC_MOUSE_PER_COUNT, PITCH_MIN_DEG, PITCH_MAX_DEG);
    }

    if (GIMBAL_YAW_LOCAL_ENABLED && allow_legacy_yaw_target)
    {
        const float yaw_target = Clamp_Float(Target_Yaw + manual_yaw * YAW_MANUAL_STEP_DEG + mouse_yaw, YAW_MIN_DEG, YAW_MAX_DEG);
        Target_Yaw = Move_Towards(Target_Yaw, yaw_target, YAW_TARGET_STEP_MAX);
    }
    /* [Pitch遥控器增量控制 2026-11-01] 手动增量统一限速，防止超范围摇杆值或回中后的鼠标微调绕过73deg/s上限。 */
    Target_Pitch = Move_Towards(Target_Pitch, pitch_target, PITCH_INC_PER_CYCLE_DEG);
#endif

    Target_Pitch = Clamp_Float(Target_Pitch, PITCH_MIN_DEG, PITCH_MAX_DEG);
}

void Class_Gimbal::Update_Output_For_PC()
{
    bool quaternion_ok = false;
    bool euler_ok = false;
    float pc_yaw_deg = Get_Yaw_Feedback_Deg();
    float pc_pitch_deg = Get_Pitch_Feedback_Deg();

    const Enum_Imu_Source pc_imu_source = (Pitch_Imu_Source != Imu_Source_None) ? Pitch_Imu_Source : Yaw_Imu_Source;
#if USER_TASK_ENABLE_DM_IMU
    if (pc_imu_source == Imu_Source_DM && DM_IMU_Device != nullptr)
    {
        const float *q = DM_IMU_Device->Get_Quaternion();
        Output_Quaternion[0] = q[0];
        Output_Quaternion[1] = q[1];
        Output_Quaternion[2] = q[2];
        Output_Quaternion[3] = q[3];
        pc_yaw_deg = DM_IMU_Device->Get_Yaw();
        pc_pitch_deg = DM_IMU_Device->Get_Pitch();
        quaternion_ok = true;
        euler_ok = true;
    }
#endif
#if USER_TASK_ENABLE_BOARD_IMU
    if (!quaternion_ok && pc_imu_source == Imu_Source_Board && Board_IMU_Device != nullptr)
    {
        /* 发给 PC 的 q/yaw/pitch 必须来自同一套 IMU 欧拉角。 */
        const float roll_deg = Board_IMU_Device->Get_Roll();
        const float pitch_deg = Board_IMU_Device->Get_Pitch();
        const float yaw_deg = Board_IMU_Device->Get_Yaw();

        const float roll = roll_deg * 0.5f * 0.017453292519943295f;
        const float pitch = pitch_deg * 0.5f * 0.017453292519943295f;
        const float yaw = yaw_deg * 0.5f * 0.017453292519943295f;
        const float cr = cosf(roll);
        const float sr = sinf(roll);
        const float cp = cosf(pitch);
        const float sp = sinf(pitch);
        const float cy = cosf(yaw);
        const float sy = sinf(yaw);
        Output_Quaternion[0] = cr * cp * cy + sr * sp * sy;
        Output_Quaternion[1] = sr * cp * cy - cr * sp * sy;
        Output_Quaternion[2] = cr * sp * cy + sr * cp * sy;
        Output_Quaternion[3] = cr * cp * sy - sr * sp * cy;
        pc_yaw_deg = yaw_deg;
        pc_pitch_deg = pitch_deg;
        quaternion_ok = true;
        euler_ok = true;
    }
#endif
    if (!quaternion_ok)
    {
        Output_Quaternion[0] = 1.0f;
        Output_Quaternion[1] = 0.0f;
        Output_Quaternion[2] = 0.0f;
        Output_Quaternion[3] = 0.0f;
    }

    if (!euler_ok)
    {
        pc_yaw_deg = Get_Yaw_Feedback_Deg();
        pc_pitch_deg = Get_Pitch_Feedback_Deg();
    }

    Output_Yaw_For_PC = pc_yaw_deg;
    Output_Pitch_For_PC = pc_pitch_deg;
}

void Class_Gimbal::TIM_Calculate_PeriodElapsedCallback()
{
    if (GIMBAL_YAW_LOCAL_ENABLED)
    {
        Yaw_Motor.TIM_Calculate_PeriodElapsedCallback();
    }
    Update_Board_Imu_Ctrl_Filter();
    Refresh_Imu_Control_State();
    Update_Target_From_Input();
    const uint32_t now_tick = HAL_GetTick();

    /* [Small-yaw diagnostics 2026-08-01]
     * Publish the fixed-zero mapping and both physical/safety margins as direct
     * variables for CLion real-time monitoring. Negative margin means outside. */
    Small_Yaw_Encoder_Absolute_Deg = Wrap_Deg(Yaw_Motor.Get_Now_Angle_Deg());
    Small_Yaw_Rel_Deg = Get_Yaw_Encoder_Feedback_Deg();
    const float small_yaw_right_mechanical_margin =
        Small_Yaw_Rel_Deg - Gimbal_Tune::SMALL_YAW_MECHANICAL_RIGHT_LIMIT_DEG;
    const float small_yaw_left_mechanical_margin =
        Gimbal_Tune::SMALL_YAW_MECHANICAL_LEFT_LIMIT_DEG - Small_Yaw_Rel_Deg;
    Small_Yaw_Mechanical_Margin_Deg =
        (small_yaw_right_mechanical_margin < small_yaw_left_mechanical_margin) ?
        small_yaw_right_mechanical_margin : small_yaw_left_mechanical_margin;
    const float small_yaw_right_safe_margin = Small_Yaw_Rel_Deg - Small_Yaw_Safe_Min_Deg;
    const float small_yaw_left_safe_margin = Small_Yaw_Safe_Max_Deg - Small_Yaw_Rel_Deg;
    Small_Yaw_Safe_Margin_Deg =
        (small_yaw_right_safe_margin < small_yaw_left_safe_margin) ?
        small_yaw_right_safe_margin : small_yaw_left_safe_margin;
    Small_Yaw_Zero_Valid = Gimbal_Is_Finite(Small_Yaw_Encoder_Absolute_Deg) &&
        Gimbal_Is_Finite(Small_Yaw_Rel_Deg) &&
        (Small_Yaw_Rel_Deg >= (Gimbal_Tune::SMALL_YAW_MECHANICAL_RIGHT_LIMIT_DEG -
                               Gimbal_Tune::SMALL_YAW_MECHANICAL_VALID_MARGIN_DEG)) &&
        (Small_Yaw_Rel_Deg <= (Gimbal_Tune::SMALL_YAW_MECHANICAL_LEFT_LIMIT_DEG +
                               Gimbal_Tune::SMALL_YAW_MECHANICAL_VALID_MARGIN_DEG));
    Small_Yaw_Inside_Safe_Range = Small_Yaw_Zero_Valid &&
        (Small_Yaw_Rel_Deg >= Gimbal_Tune::SMALL_YAW_SAFE_MIN_DEG) &&
        (Small_Yaw_Rel_Deg <= Gimbal_Tune::SMALL_YAW_SAFE_MAX_DEG);
    Small_Yaw_Startup_Angle_Valid = Small_Yaw_Zero_Valid &&
        (Small_Yaw_Rel_Deg >= YAW_MIN_DEG) && (Small_Yaw_Rel_Deg <= YAW_MAX_DEG);
    // [2026-09-15] 轻微惯性超调继续原闭环制动，避免目标边界附近就清PID、降电流并重做接管。
    Small_Yaw_Running_Range_Valid = Small_Yaw_Zero_Valid && Gimbal_Yaw_Policy::Can_Track(
        Small_Yaw_Rel_Deg, YAW_MIN_DEG, YAW_MAX_DEG, Small_Yaw_Control_Synchronized);
    /* [Small-yaw recovery diagnostics 2026-08-01]
     * Preserve 0xFFFFFFFF as the clear "never received" value. Outside +/-80
     * is a hard cutoff unless the supervised low-authority recovery is active. */
    const uint32_t small_yaw_last_rx_tick = Yaw_Motor.Get_Last_Rx_Tick();
    Small_Yaw_Feedback_Age_Ms = (small_yaw_last_rx_tick != 0U) ?
                                (now_tick - small_yaw_last_rx_tick) : 0xFFFFFFFFU;
    Small_Yaw_Feedback_Ready = Is_Yaw_Feedback_Ready();
    Small_Yaw_Limit_Cutoff_Active = GIMBAL_YAW_LOCAL_ENABLED &&
        (small_yaw_last_rx_tick != 0U) &&
        (Small_Yaw_Feedback_Age_Ms <= SMALL_YAW_FEEDBACK_TIMEOUT_MS) &&
        !Small_Yaw_Inside_Safe_Range &&
        !Small_Yaw_Recovery_Active;
    Debug_Yaw_Encoder_Deg = Small_Yaw_Rel_Deg;
    Debug_Pitch_Encoder_Deg = Get_Pitch_Encoder_Feedback_Deg();
    Debug_Imu_Yaw_Rel_Deg = Get_Imu_Yaw_Rel_Deg();
    Debug_Pitch_Imu_Raw_Deg = Get_Pitch_Imu_Raw_Deg();
    Debug_Imu_Pitch_Rel_Deg = Get_Imu_Pitch_Rel_Deg();
    Debug_Pitch_Imu_Map_Deg = Debug_Imu_Pitch_Rel_Deg;
    const bool pitch_imu_selected_for_home = Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None);
    Debug_Yaw_Home_Target = YAW_HOME_ENCODER_DEG;
    Debug_Pitch_Home_Target = pitch_imu_selected_for_home ? PITCH_CONTROL_ZERO_DEG_LOCAL : PITCH_HOME_ENCODER_DEG;

    /* [Small-yaw feedback safety 2026-08-01]
     * Homing readiness now uses the same fresh-frame and coordinate checks as
     * normal control instead of only the slower 100 ms motor alive flag. */
    const bool base_feedback_ready = ((!GIMBAL_YAW_LOCAL_ENABLED) || Small_Yaw_Feedback_Ready) &&
                                      (Pitch_Motor.Feedback_Rx_Count != 0U) &&
                                      ((now_tick - Pitch_Motor.Get_Last_Rx_Tick()) <= GIMBAL_FEEDBACK_TIMEOUT_MS); // [2026-09-15] 回零也要求首帧已到。
    const float pitch_feedback_dps = Get_Pitch_Feedback_Dps();

    /* [双YAW小YAW目标安全应用点 2026-08-02]
     * 新增：必须等本周期最新6020反馈、机械零点和安全区全部刷新后，才允许把缓存请求写入Target_Yaw。
     * 请求无效时保持双YAW所有权并逐周期同步当前角，绝不退回旧手动积分；越界恢复仍在后续状态机中优先接管。 */
    Small_Yaw_Output_Allowed = false;
    Dual_Yaw_Target_Rate_Applied_Dps = 0.0f;
    const bool dual_yaw_target_safety_ready = !Standby_Mode && !Homing_Active &&
        Small_Yaw_Feedback_Ready && Small_Yaw_Zero_Valid &&
        Small_Yaw_Inside_Safe_Range && Small_Yaw_Running_Range_Valid && // [2026-09-15] 共用运行反馈容差。
        !Small_Yaw_Recovery_Active && !Small_Yaw_Recovery_Fault;
    if (Dual_Yaw_Target_Override_Enable)
    {
        const bool sequence_confirmed = !Dual_Yaw_Target_Resync_Pending &&
            (Dual_Yaw_Target_Ack_Seq == Dual_Yaw_Target_Resync_Seq);
        if (dual_yaw_target_safety_ready &&
            Dual_Yaw_Target_Request_Valid && sequence_confirmed)
        {
            const float requested_target_deg = Clamp_Float(
                Dual_Yaw_Target_Request_Deg, YAW_MIN_DEG, YAW_MAX_DEG);
            const float old_target_deg = Target_Yaw;
            Target_Yaw = Move_Towards(Target_Yaw,
                                      requested_target_deg,
                                      YAW_TARGET_STEP_MAX);
            if (Dual_Yaw_Target_Override_Armed_Last)
            {
                // If the local angle slew is active, feed forward that applied
                // ramp instead of a request that has not yet reached the PID.
                const float applied_rate = std::fabs(Target_Yaw - requested_target_deg) > 0.001f ?
                    (Target_Yaw - old_target_deg) / GIMBAL_DT : Dual_Yaw_Target_Rate_Request_Dps;
                Dual_Yaw_Target_Rate_Applied_Dps = Clamp_Float(
                    applied_rate, -YAW_ANGLE_OUT_MAX_DPS_DM, YAW_ANGLE_OUT_MAX_DPS_DM);
            }
            Dual_Yaw_Target_Override_Armed = true;
            Dual_Yaw_Target_Override_Block_Reason = 0U;
        }
        else
        {
            Dual_Yaw_Target_Override_Armed = false;
            if (dual_yaw_target_safety_ready)
            {
                Target_Yaw = Clamp_Float(Get_Yaw_Feedback_Deg(),
                                         YAW_MIN_DEG,
                                         YAW_MAX_DEG);
                Small_Yaw_Control_Synchronized = false;
            }

            if (!Dual_Yaw_Target_Request_Valid)
            {
                Dual_Yaw_Target_Override_Block_Reason = 2U;
            }
            else if (!sequence_confirmed)
            {
                Dual_Yaw_Target_Override_Block_Reason = 3U;
            }
            else
            {
                Dual_Yaw_Target_Override_Block_Reason = 4U;
            }
        }
    }
    else
    {
        Dual_Yaw_Target_Override_Armed = false;
        Dual_Yaw_Target_Override_Block_Reason = 1U;
    }
    if (Dual_Yaw_Target_Override_Armed && !Dual_Yaw_Target_Override_Armed_Last)
    {
        ++Dual_Yaw_Target_Takeover_Count;
    }
    Dual_Yaw_Target_Override_Armed_Last = Dual_Yaw_Target_Override_Armed;

    /* [Small-YAW STA 2026-11-26] 每周期先清零，只有正常 STA 分支才写入。
     * 待机/回零/回收/P-P/失能时 CLion 看到的 STA 诊断量必须明确为 0，而不是上一拍残留。 */
    Debug_Yaw_STA_S = 0.0f;
    Debug_Yaw_STA_Q = 0.0f;
    Debug_Yaw_STA_Correction = 0.0f;
    Debug_Yaw_STA_Compensation = 0.0f;
    Debug_Yaw_STA_Requested = 0.0f;
    Debug_Yaw_STA_Output = 0.0f;
    Debug_Yaw_STA_Flags = 0U;
    Debug_Yaw_STA_Snapshot = {};

    if (Standby_Mode)
    {
        Control_Unlock = false;
        Homing_Active = false;
        Use_Imu_Control = false;
        Use_Yaw_Imu_Control = false;
        Use_Pitch_Imu_Control = false;
        /* [Small-yaw startup safety 2026-08-01]
         * Standby always invalidates synchronization while output stays zero. */
        Small_Yaw_Control_Synchronized = false;
        Last_Yaw_Output_Current = 0.0f;
        Debug_Yaw_Current_Command = 0.0f;
        Yaw_Current_Filter.Set_Now(0.0f);
        Yaw_Current_Filter.TIM_Calculate_PeriodElapsedCallback();
        Yaw_Motor.Set_Target_Current(0.0f);
        Yaw_Motor.Reset_Control();
        Pitch_Motor.Set_Target_Current(0.0f);
        Pitch_Current_Command = 0.0f;
        Pitch_Gravity_Torque = 0.0f;
        Pitch_Motor.Reset_Control();
        Debug_Pitch_Feedback_Source = 0.0f;
    }
    else if (Homing_Active)
    {
        /* [Small-yaw limit safety 2026-08-01]
         * Homing is allowed only with fresh, plausible feedback inside the
         * +/-80 deg safety range; outside it the operator must recover in standby. */
        if (GIMBAL_YAW_LOCAL_ENABLED && Small_Yaw_Feedback_Ready && Small_Yaw_Inside_Safe_Range)
        {
            /* [小YAW输出许可诊断补全 2026-08-02]
             * 修复：回中通道实际允许YAW电流时也发布true，避免监测量漏报非正常控制通道。 */
            Small_Yaw_Output_Allowed = true;
            PID_Yaw_Out.Set_Target(YAW_HOME_ENCODER_DEG);
            PID_Yaw_Out.Set_Now(Debug_Yaw_Encoder_Deg);
            PID_Yaw_Out.TIM_Calculate_PeriodElapsedCallback();
            Debug_Yaw_Target_Speed = PID_Yaw_Out.Get_Out();

            PID_Yaw_In.Set_Target(Debug_Yaw_Target_Speed);
            PID_Yaw_In.Set_Now(Get_Yaw_Feedback_Dps());
            PID_Yaw_In.TIM_Calculate_PeriodElapsedCallback();
            const float yaw_current_raw = Clamp_Float(PID_Yaw_In.Get_Out(),
                                                     -YAW_CURRENT_LIMIT_RAW_DM,
                                                     YAW_CURRENT_LIMIT_RAW_DM);
            Last_Yaw_Output_Current = Move_Towards(Last_Yaw_Output_Current,
                                                   yaw_current_raw,
                                                   YAW_CURRENT_SLEW_RAW_PER_CYCLE_DM);
            Debug_Yaw_Current_Command = Last_Yaw_Output_Current;
            Yaw_Motor.Set_Target_Current(Debug_Yaw_Current_Command);
        }
        else
        {
            Debug_Yaw_Target_Speed = 0.0f;
            Debug_Yaw_Current_Command = 0.0f;
            Last_Yaw_Output_Current = 0.0f;
            Yaw_Current_Filter.Set_Now(0.0f);
            Yaw_Current_Filter.TIM_Calculate_PeriodElapsedCallback();
            Yaw_Motor.Set_Target_Current(0.0f);
            PID_Yaw_Out.Reset();
            PID_Yaw_In.Reset();
        }

        Debug_Pitch_Target_Speed = 0.0f;
        const bool pitch_imu_selected = Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None);
        const bool pitch_imu_ready = (!pitch_imu_selected) || Is_Pitch_Imu_Ready();
        const float pitch_home_target = pitch_imu_selected ? PITCH_CONTROL_ZERO_DEG_LOCAL : PITCH_HOME_ENCODER_DEG;
        const float pitch_home_feedback = pitch_imu_selected ? Get_Pitch_Feedback_Deg() : Debug_Pitch_Encoder_Deg;
        const float pitch_home_speed = pitch_imu_selected ? pitch_feedback_dps : Pitch_Motor.Get_Encoder_Vel_Dps();
        const Struct_Gimbal_Pitch_Control_Output pitch_home_out =
            Pitch_Motor.Calculate_Home_Control(pitch_home_target,
                                               pitch_home_feedback,
                                               pitch_home_speed);
        Pitch_Gravity_Torque = pitch_home_out.gravity_current_raw;
        Pitch_Current_Command = pitch_home_out.output_current_raw;
        Debug_Pitch_Current_Command = Pitch_Current_Command;
        const bool yaw_home_ok = (!GIMBAL_YAW_LOCAL_ENABLED) ||
                                 (std::fabs(Debug_Yaw_Encoder_Deg - YAW_HOME_ENCODER_DEG) <= HOME_YAW_TOLERANCE_DEG);
        const bool pitch_home_ok = std::fabs(pitch_home_feedback - pitch_home_target) <= HOME_PITCH_TOLERANCE_DEG;
        if (base_feedback_ready && pitch_imu_ready && yaw_home_ok && pitch_home_ok && std::fabs(pitch_home_speed) <= HOME_PITCH_SPEED_TOLERANCE_DPS)
        {
            if (Home_Stable_Tick == 0U) Home_Stable_Tick = now_tick;
            if ((now_tick - Home_Stable_Tick) >= HOME_STABLE_TIME_MS)
            {
                Capture_Imu_Zero();
                Homing_Active = false;
                Refresh_Imu_Control_State();
                Control_Unlock = true;
                PID_Yaw_Out.Reset();
                PID_Yaw_In.Reset();
                /* [Small-yaw homing transition 2026-08-01]
                 * Force one bumpless synchronization cycle before normal output. */
                Small_Yaw_Control_Synchronized = false;
                Pitch_Motor.Reset_Control();
                Target_Yaw = Clamp_Float(Get_Yaw_Feedback_Deg(), YAW_MIN_DEG, YAW_MAX_DEG);
                Sync_Pitch_Control_To_Feedback();
            }
        }
        else
        {
            Home_Stable_Tick = 0U;
        }
    }
    else
    {
        const bool yaw_ready = Small_Yaw_Feedback_Ready;
        const bool pitch_ready = Is_Pitch_Feedback_Ready();
        const bool yaw_feedback_permitted = GIMBAL_YAW_LOCAL_ENABLED &&
                                            yaw_ready && Small_Yaw_Zero_Valid;
        bool yaw_sync_hold_this_cycle = false;

        /* 分轴解锁：PITCH 不再被 YAW6020 online 状态卡住。
         * - YAW ready：本板 6020 用编码器反馈做有限角度闭环；
         * - YAW 不 ready：只清 YAW 输出；
         * - PITCH ready：4310 + PITCH IMU 独立闭环，照常写 0x3FE；
         * - PITCH 不 ready：只清 PITCH 输出。
         */
        const float yaw_feedback_deg = Get_Yaw_Feedback_Deg();
        const float pitch_feedback_deg = Get_Pitch_Feedback_Deg();
        Debug_Yaw_Feedback_Deg = yaw_feedback_deg;
        Debug_Pitch_Feedback_Deg = pitch_feedback_deg;
        Debug_Pitch_Feedback_Dps = pitch_feedback_dps;

        /* [小YAW启动及运行中越界恢复 2026-08-03]
         * 修改：恢复入口依据每周期运行范围有效性判断（启动±73deg、已同步±77deg），因此既处理限位外启动，也处理运行中因惯性越界；
         * 恢复目标固定在限位内±71deg，并使用较低速度/电流权限。 */
        const float small_yaw_abs_deg = std::fabs(Small_Yaw_Rel_Deg);
        if (!yaw_feedback_permitted)
        {
            Small_Yaw_Recovery_Active = false;
            Small_Yaw_Control_Synchronized = false;
        }
        else if (Small_Yaw_Recovery_Fault)
        {
            /* [Small-yaw recovery fault latch 2026-08-01]
             * A motion-supervision fault keeps YAW at zero current until the
             * operator explicitly enters standby and enables again. */
            Small_Yaw_Recovery_Active = false;
            Small_Yaw_Control_Synchronized = false;
        }
        else if (Small_Yaw_Recovery_Active)
        {
            Small_Yaw_Recovery_Age_Ms = now_tick - Small_Yaw_Recovery_Start_Tick;
            Small_Yaw_Recovery_Progress_Deg =
                Small_Yaw_Recovery_Start_Abs_Deg - small_yaw_abs_deg;

            if (small_yaw_abs_deg <= Gimbal_Tune::SMALL_YAW_RECOVERY_EXIT_ABS_DEG)
            {
                /* [小YAW恢复退出阈值同步 2026-08-03]
                 * 回到±72deg以内后按实际反馈无扰同步，并保持一个完整零电流周期后交还摇杆控制。 */
                Small_Yaw_Recovery_Active = false;
                Target_Yaw = yaw_feedback_deg;
                PID_Yaw_Out.Reset();
                PID_Yaw_In.Reset();
                /* [Small-YAW STA 2026-11-26] 回收退出后正常闭环要冷启动，不能带着回收期间的旧状态。 */
                Yaw_Motor.Reset_Control();
                Yaw_Motor.Sync_Filter_Omega_To_Feedback();
                Yaw_Current_Filter.Set_Now(0.0f);
                Yaw_Current_Filter.TIM_Calculate_PeriodElapsedCallback();
                Last_Yaw_Output_Current = 0.0f;
                Debug_Yaw_Target_Speed = 0.0f;
                Debug_Yaw_Current_Command = 0.0f;
                Yaw_Motor.Set_Target_Current(0.0f);
                Small_Yaw_Control_Synchronized = true;
                yaw_sync_hold_this_cycle = true;
            }
            else if (Small_Yaw_Recovery_Age_Ms >= Gimbal_Tune::SMALL_YAW_RECOVERY_TIMEOUT_MS)
            {
                /* [Small-yaw recovery timeout 2026-08-01]
                 * Stop instead of continuing to push against a blocked mechanism. */
                Small_Yaw_Recovery_Active = false;
                Small_Yaw_Recovery_Fault = true;
                Small_Yaw_Recovery_Fault_Code = Gimbal_Tune::SMALL_YAW_RECOVERY_FAULT_TIMEOUT;
                Small_Yaw_Control_Synchronized = false;
            }
            else if (Small_Yaw_Recovery_Age_Ms <
                     Gimbal_Tune::SMALL_YAW_RECOVERY_INERTIA_GRACE_MS)
            {
                /* [小YAW惯性外移误故障修复 2026-08-03]
                 * 修复：高速越过限位后的前150ms允许机构短暂继续外移；恢复输出方向仍由后续inward-only门限制。
                 * 每周期以当前位置重建方向及进度基准，宽限结束后才恢复0.5deg反向监督和500ms进度监督。 */
                Small_Yaw_Recovery_Best_Abs_Deg = small_yaw_abs_deg;
                Small_Yaw_Recovery_Checkpoint_Abs_Deg = small_yaw_abs_deg;
                Small_Yaw_Recovery_Last_Check_Tick = now_tick;
                Target_Yaw = Small_Yaw_Recovery_Target_Deg;
            }
            else if (small_yaw_abs_deg >
                     (Small_Yaw_Recovery_Best_Abs_Deg +
                      Gimbal_Tune::SMALL_YAW_RECOVERY_OUTWARD_FAULT_DEG))
            {
                /* [Small-yaw recovery direction supervision 2026-08-01]
                 * Abort if the absolute offset grows by more than 0.5 deg from
                 * the best reached point; this catches a wrong motor/sign chain. */
                Small_Yaw_Recovery_Active = false;
                Small_Yaw_Recovery_Fault = true;
                Small_Yaw_Recovery_Fault_Code = Gimbal_Tune::SMALL_YAW_RECOVERY_FAULT_OUTWARD;
                Small_Yaw_Control_Synchronized = false;
            }
            else
            {
                if (small_yaw_abs_deg < Small_Yaw_Recovery_Best_Abs_Deg)
                {
                    Small_Yaw_Recovery_Best_Abs_Deg = small_yaw_abs_deg;
                }

                if ((now_tick - Small_Yaw_Recovery_Last_Check_Tick) >=
                    Gimbal_Tune::SMALL_YAW_RECOVERY_PROGRESS_WINDOW_MS)
                {
                    const float recovery_window_progress_deg =
                        Small_Yaw_Recovery_Checkpoint_Abs_Deg - small_yaw_abs_deg;
                    if (recovery_window_progress_deg <
                        Gimbal_Tune::SMALL_YAW_RECOVERY_MIN_PROGRESS_DEG)
                    {
                        /* [Small-yaw recovery progress supervision 2026-08-01]
                         * Require at least 0.5 deg inward movement per 500 ms. */
                        Small_Yaw_Recovery_Active = false;
                        Small_Yaw_Recovery_Fault = true;
                        Small_Yaw_Recovery_Fault_Code =
                            Gimbal_Tune::SMALL_YAW_RECOVERY_FAULT_NO_PROGRESS;
                        Small_Yaw_Control_Synchronized = false;
                    }
                    else
                    {
                        Small_Yaw_Recovery_Checkpoint_Abs_Deg = small_yaw_abs_deg;
                        Small_Yaw_Recovery_Last_Check_Tick = now_tick;
                    }
                }

                if (Small_Yaw_Recovery_Active)
                {
                    /* [Small-yaw recovery target ownership 2026-08-01]
                     * Override manual/auto-aim YAW every cycle during recovery;
                     * PITCH target generation above remains independent. */
                    Target_Yaw = Small_Yaw_Recovery_Target_Deg;
                }
            }
        }
        else if (!Small_Yaw_Running_Range_Valid) // [2026-09-15] 仅启动越73或运行越77才进入低速恢复。
        {
            /* [小YAW限位外恢复入口同步 2026-08-03]
             * 启动越过±73deg或已同步运行越过±77deg时，选择同侧限位内±71deg目标，清旧PID/滤波并保持本2ms周期零电流。 */
            Small_Yaw_Recovery_Active = true;
            ++Small_Yaw_Recovery_Enter_Count; // [2026-09-15] 记录真实状态跳变，定位边界反复恢复。
            Small_Yaw_Recovery_Fault = false;
            Small_Yaw_Recovery_Fault_Code = Gimbal_Tune::SMALL_YAW_RECOVERY_FAULT_NONE;
            Small_Yaw_Recovery_Target_Deg = (Small_Yaw_Rel_Deg > 0.0f) ?
                Gimbal_Tune::SMALL_YAW_RECOVERY_POS_TARGET_DEG :
                Gimbal_Tune::SMALL_YAW_RECOVERY_NEG_TARGET_DEG;
            Small_Yaw_Recovery_Start_Abs_Deg = small_yaw_abs_deg;
            Small_Yaw_Recovery_Progress_Deg = 0.0f;
            Small_Yaw_Recovery_Best_Abs_Deg = small_yaw_abs_deg;
            Small_Yaw_Recovery_Checkpoint_Abs_Deg = small_yaw_abs_deg;
            Small_Yaw_Recovery_Start_Tick = now_tick;
            Small_Yaw_Recovery_Last_Check_Tick = now_tick;
            Small_Yaw_Recovery_Age_Ms = 0U;
            Target_Yaw = Small_Yaw_Recovery_Target_Deg;
            PID_Yaw_Out.Reset();
            PID_Yaw_In.Reset();
            /* [Small-YAW STA 2026-11-26] 回收期间不进 STA；入口清一次，防止 z 在限位附近继续积分。 */
            Yaw_Motor.Reset_Control();
            Yaw_Motor.Sync_Filter_Omega_To_Feedback();
            Yaw_Current_Filter.Set_Now(0.0f);
            Yaw_Current_Filter.TIM_Calculate_PeriodElapsedCallback();
            Last_Yaw_Output_Current = 0.0f;
            Debug_Yaw_Target_Speed = 0.0f;
            Debug_Yaw_Current_Command = 0.0f;
            Yaw_Motor.Set_Target_Current(0.0f);
            Small_Yaw_Control_Synchronized = true;
            yaw_sync_hold_this_cycle = true;
        }
        else if (!Small_Yaw_Control_Synchronized)
        {
            /* [Small-yaw bumpless normal synchronization 2026-08-01]
             * For an in-range start or feedback recovery, capture the actual
             * position and hold one full zero-current cycle before normal PID. */
            Target_Yaw = yaw_feedback_deg;
            PID_Yaw_Out.Reset();
            PID_Yaw_In.Reset();
            /* [Small-YAW STA 2026-11-26] 首次有效/反馈恢复的零电流同步周期同时清 STA，
             * 下一拍从 Last_Output_Raw=0 冷启动，避免继承待机前的 z 或斜率。 */
            Yaw_Motor.Reset_Control();
            Yaw_Motor.Sync_Filter_Omega_To_Feedback();
            Yaw_Current_Filter.Set_Now(0.0f);
            Yaw_Current_Filter.TIM_Calculate_PeriodElapsedCallback();
            Last_Yaw_Output_Current = 0.0f;
            Debug_Yaw_Target_Speed = 0.0f;
            Debug_Yaw_Current_Command = 0.0f;
            Yaw_Motor.Set_Target_Current(0.0f);
            Small_Yaw_Control_Synchronized = true;
            /* [双YAW接管确认 2026-08-02]
             * 新增：只有完成当前角同步、清PID/滤波并保持完整零电流周期后，才回写请求序号Ack。 */
            if (Dual_Yaw_Target_Override_Enable && Dual_Yaw_Target_Resync_Pending)
            {
                Dual_Yaw_Target_Ack_Seq = Dual_Yaw_Target_Resync_Seq;
                Dual_Yaw_Target_Resync_Pending = false;
            }
            yaw_sync_hold_this_cycle = true;
        }

        /* [Small-yaw recovery diagnostic refresh 2026-08-01]
         * Re-evaluate after this cycle's state transition so CLion does not show
         * a one-tick stale cutoff flag on recovery entry or fault latch. */
        Small_Yaw_Limit_Cutoff_Active = GIMBAL_YAW_LOCAL_ENABLED &&
            (small_yaw_last_rx_tick != 0U) &&
            (Small_Yaw_Feedback_Age_Ms <= SMALL_YAW_FEEDBACK_TIMEOUT_MS) &&
            !Small_Yaw_Inside_Safe_Range &&
            !Small_Yaw_Recovery_Active;

        /* [双YAW正常输出许可 2026-08-02]
         * 修改：正常小YAW闭环额外要求双YAW目标已Armed；越界恢复通道不受此门影响。 */
        const bool dual_yaw_target_source_ready = !Dual_Yaw_Target_Override_Enable ||
                                                   Dual_Yaw_Target_Override_Armed;
        const bool yaw_normal_control_permitted = yaw_feedback_permitted &&
                                                  Small_Yaw_Inside_Safe_Range &&
                                                  Small_Yaw_Running_Range_Valid && // [2026-09-15] 73~77度保留原PID向内制动。
                                                  dual_yaw_target_source_ready &&
                                                  !Small_Yaw_Recovery_Fault;
        const bool yaw_recovery_control_permitted = yaw_feedback_permitted &&
                                                    Small_Yaw_Recovery_Active &&
                                                    !Small_Yaw_Recovery_Fault;
        const bool yaw_output_allowed =
                                        (yaw_normal_control_permitted ||
                                         yaw_recovery_control_permitted) &&
                                         Small_Yaw_Control_Synchronized &&
                                         !yaw_sync_hold_this_cycle;
        Small_Yaw_Output_Allowed = yaw_output_allowed;
        Control_Unlock = yaw_output_allowed || pitch_ready;

        if (yaw_output_allowed)
        {
            if (Gimbal_Tune::YAW_USE_LINEAR_STA && !yaw_recovery_control_permitted)
            {
                /* [Small-YAW STA 2026-11-26]
                 * 正常闭环走线性滑模 + STA；限位回收通道仍走下面的 P-P。
                 * STA 内部已含目标微分前馈，这里不再叠加 Dual_Yaw_Target_Rate_Applied_Dps，
                 * 避免目标斜坡期间重复计入；该变量保留给 P-P 回退和诊断。
                 */
                const Struct_Gimbal_Yaw_Control_Output yaw_ctrl =
                    Yaw_Motor.Calculate_Control(Target_Yaw, yaw_feedback_deg,
                                                Get_Yaw_Feedback_Dps(), GIMBAL_DT);
                const LinearSTADebug &yaw_sta = Yaw_Motor.Get_STA_Debug();
                Debug_Yaw_STA_Snapshot = yaw_sta;
                Debug_Yaw_STA_S = yaw_sta.s;
                Debug_Yaw_STA_Q = yaw_sta.q;
                Debug_Yaw_STA_Correction = yaw_sta.correction;
                Debug_Yaw_STA_Compensation = yaw_sta.compensation;
                Debug_Yaw_STA_Requested = yaw_sta.requested;
                Debug_Yaw_STA_Output = yaw_sta.output;
                Debug_Yaw_STA_Flags = yaw_sta.flags;
                Debug_Yaw_Target_Speed = yaw_ctrl.target_omega_dps;
                Debug_Yaw_Current_Command = yaw_ctrl.output_current_raw;
                Last_Yaw_Output_Current = yaw_ctrl.output_current_raw;
                Yaw_Motor.Set_Target_Current(yaw_ctrl.output_current_raw);
                /* [Small-YAW STA 2026-11-26] STA 使用内部目标微分前馈；对外保持0，
                 * 避免 CLion 的 Dual_Yaw_Target_Rate_Applied_Dps 与实际叠加量不一致。 */
                Dual_Yaw_Target_Rate_Applied_Dps = 0.0f;
            }
            else
            {
                /* 上板有限位 YAW 固定为编码器限角闭环。
                 * 真正 360° YAW 不在这里闭环，而是通过 Board_Link 0x312 的 IMU yaw_total/yaw_rate 给下板。
                 * 本分支同时承担：限位回收（低权限、只许向内）和 YAW_USE_LINEAR_STA=false 的编译回退。
                 */
                PID_Yaw_Out.Set_Target(Target_Yaw);
                PID_Yaw_Out.Set_Now(yaw_feedback_deg);
                PID_Yaw_Out.TIM_Calculate_PeriodElapsedCallback();
                float yaw_target_speed_dps = PID_Yaw_Out.Get_Out();
                if (!yaw_recovery_control_permitted && Dual_Yaw_Target_Override_Armed)
                {
                    yaw_target_speed_dps = Clamp_Float(
                        yaw_target_speed_dps + Dual_Yaw_Target_Rate_Applied_Dps,
                        -YAW_ANGLE_OUT_MAX_DPS_DM, YAW_ANGLE_OUT_MAX_DPS_DM);
                }
                else
                {
                    Dual_Yaw_Target_Rate_Applied_Dps = 0.0f;
                }
                if (yaw_recovery_control_permitted)
                {
                    /* [Small-yaw inward-only recovery 2026-08-01]
                     * Positive-side recovery may only command negative speed;
                     * negative-side recovery may only command positive speed. */
                    if (Small_Yaw_Recovery_Target_Deg > 0.0f)
                    {
                        yaw_target_speed_dps = Clamp_Float(
                            yaw_target_speed_dps,
                            -Gimbal_Tune::SMALL_YAW_RECOVERY_SPEED_LIMIT_DPS,
                            0.0f);
                    }
                    else
                    {
                        yaw_target_speed_dps = Clamp_Float(
                            yaw_target_speed_dps,
                            0.0f,
                            Gimbal_Tune::SMALL_YAW_RECOVERY_SPEED_LIMIT_DPS);
                    }
                }
                Debug_Yaw_Target_Speed = yaw_target_speed_dps;

                PID_Yaw_In.Set_Target(Debug_Yaw_Target_Speed);
                PID_Yaw_In.Set_Now(Get_Yaw_Feedback_Dps());
                PID_Yaw_In.TIM_Calculate_PeriodElapsedCallback();
                /* [Small-yaw recovery current authority 2026-08-01]
                 * Recovery uses 3000 raw and 200 raw/2 ms; normal control retains
                 * the existing 15000 raw and 4000 raw/2 ms limits. */
                const float yaw_current_limit_raw = yaw_recovery_control_permitted ?
                    Gimbal_Tune::SMALL_YAW_RECOVERY_CURRENT_LIMIT_RAW :
                    YAW_CURRENT_LIMIT_RAW_DM;
                const float yaw_current_slew_raw = yaw_recovery_control_permitted ?
                    Gimbal_Tune::SMALL_YAW_RECOVERY_CURRENT_SLEW_RAW_PER_CYCLE :
                    YAW_CURRENT_SLEW_RAW_PER_CYCLE_DM;
                const float yaw_current_raw = Clamp_Float(PID_Yaw_In.Get_Out(),
                                                         -yaw_current_limit_raw,
                                                          yaw_current_limit_raw);
                Last_Yaw_Output_Current = Move_Towards(Last_Yaw_Output_Current,
                                                       yaw_current_raw,
                                                       yaw_current_slew_raw);
                Debug_Yaw_Current_Command = Last_Yaw_Output_Current;
                Yaw_Motor.Set_Target_Current(Debug_Yaw_Current_Command);
            }
        }
        else
        {
            Debug_Yaw_Target_Speed = 0.0f;
            Debug_Yaw_Current_Command = 0.0f;
            Last_Yaw_Output_Current = 0.0f;
            Yaw_Current_Filter.Set_Now(0.0f);
            Dual_Yaw_Target_Rate_Applied_Dps = 0.0f;
            Yaw_Current_Filter.TIM_Calculate_PeriodElapsedCallback();
            Yaw_Motor.Set_Target_Current(0.0f);
            /* [Small-YAW STA 2026-11-26] 输出被任何门控禁止时同步清 STA，
             * 避免下次重新允许输出时沿用旧 z 或把旧电流当斜率起点。 */
            Yaw_Motor.Reset_Control();
            PID_Yaw_Out.Reset();
            PID_Yaw_In.Reset();
        }

        if (pitch_ready)
        {
            Debug_Pitch_Feedback_Source = (Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None)) ?
                                          static_cast<float>(Pitch_Imu_Source) : 0.0f;
            if ((now_tick - Exit_Standby_Tick) < PITCH_EXIT_STANDBY_SETTLE_MS)
            {
                Target_Pitch = pitch_feedback_deg;
                Last_Pitch_Feedback = pitch_feedback_deg;
                Debug_Pitch_Target_Speed = 0.0f;
                const Struct_Gimbal_Pitch_Control_Output pitch_start_out =
                    Pitch_Motor.Calculate_Startup_Control(pitch_feedback_deg, pitch_feedback_dps);
                Pitch_Gravity_Torque = pitch_start_out.gravity_current_raw;
                Pitch_Current_Command = pitch_start_out.output_current_raw;
            }
            else
            {
                const Struct_Gimbal_Pitch_Control_Output pitch_ctrl_out =
                    Pitch_Motor.Calculate_Cascade_Control(Target_Pitch,
                                                          pitch_feedback_deg,
                                                          pitch_feedback_dps, // Normal controller validates/logs feedback without amplitude clipping.
                                                          Debug_Pitch_Feedback_Source,
                                                          GIMBAL_DT);
                Debug_Pitch_Target_Speed = pitch_ctrl_out.target_omega_dps;
                Pitch_Gravity_Torque = pitch_ctrl_out.gravity_current_raw;
                Pitch_Current_Command = pitch_ctrl_out.output_current_raw;
            }

            Debug_Pitch_Current_Command = Pitch_Current_Command;
            Pitch_Motor.Set_Target_Current(Pitch_Current_Command);
        }
        else
        {
            Pitch_Motor.Set_Target_Current(0.0f);
            Pitch_Motor.Reset_Control();
            Pitch_Current_Command = 0.0f;
            Pitch_Gravity_Torque = 0.0f;
            Debug_Pitch_Target_Speed = 0.0f;
            Debug_Pitch_Current_Command = 0.0f;
            Debug_Pitch_Feedback_Source = (Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None)) ? -1.0f : 0.0f;
        }
    }

    if (Standby_Mode || Homing_Active)
    {
        Debug_Yaw_Feedback_Deg = Debug_Yaw_Encoder_Deg;
        const bool pitch_imu_selected = Pitch_Imu_Feedback_Enabled && (Pitch_Imu_Source != Imu_Source_None);
        if (pitch_imu_selected)
        {
            Debug_Pitch_Feedback_Deg = Get_Pitch_Feedback_Deg();
            Debug_Pitch_Feedback_Dps = Get_Pitch_Feedback_Dps();
            Debug_Pitch_Feedback_Source = Is_Pitch_Imu_Ready() ? static_cast<float>(Pitch_Imu_Source) : -1.0f;
        }
        else
        {
            Debug_Pitch_Feedback_Deg = Debug_Pitch_Encoder_Deg;
            Debug_Pitch_Feedback_Dps = Pitch_Motor.Get_Encoder_Vel_Dps();
            Debug_Pitch_Feedback_Source = 0.0f;
        }
    }

#if USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL && USER_TASK_ENABLE_MOTOR_OUTPUT && USER_TASK_ENABLE_MOTOR_YAW_6020
    Yaw_Motor.Output();
#else
    Yaw_Motor.Set_Target_Current(0.0f);
    Yaw_Motor.Output();
#endif

#if USER_TASK_ENABLE_MOTOR_OUTPUT && USER_TASK_ENABLE_MOTOR_PITCH_4310
    Pitch_Motor.Output();
#else
    Pitch_Motor.Set_Target_Current(0.0f);
    Pitch_Motor.Output();
#endif

    /* [双YAW最终采用目标观测 2026-08-02]
     * 新增：在正常控制、越界恢复和待机逻辑全部执行后发布最终Target_Yaw，避免监测到半周期旧值。 */
    /* [Pitch启动分段观测 2026-09-15]
     * 软件Enable、反馈就绪、正常闭环、最终非零缓存分开统计，不能由“没抬头”直接推断CAN拥堵。 */
    Pitch_Feedback_Ready = Is_Pitch_Feedback_Ready();
    if (Pitch_Motor.Get_Enable_Flag() && Pitch_First_Enable_Tick == 0xFFFFFFFFU)
        Pitch_First_Enable_Tick = now_tick;
    if (Pitch_Feedback_Ready && Pitch_First_Feedback_Ready_Tick == 0xFFFFFFFFU)
        Pitch_First_Feedback_Ready_Tick = now_tick;
    Pitch_Startup_Block_Reason = Standby_Mode ? 1U : !Pitch_Motor.Get_Enable_Flag() ? 2U :
        (Pitch_Motor.Feedback_Rx_Count == 0U ||
         now_tick - Pitch_Motor.Get_Last_Rx_Tick() > GIMBAL_FEEDBACK_TIMEOUT_MS) ? 3U :
        !Pitch_Feedback_Ready ? 4U : Homing_Active ? 5U :
        now_tick - Exit_Standby_Tick < PITCH_EXIT_STANDBY_SETTLE_MS ? 6U : 0U;
#if !USER_TASK_ENABLE_MOTOR_OUTPUT || !USER_TASK_ENABLE_MOTOR_PITCH_4310
    Pitch_Startup_Block_Reason = 7U;
#endif
    if (Pitch_Startup_Block_Reason == 0U && Pitch_First_Control_Tick == 0xFFFFFFFFU)
        Pitch_First_Control_Tick = now_tick;
    Dual_Yaw_Target_Applied_Deg = Target_Yaw;
    Update_Output_For_PC();
}
