/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_gimbal.h
  * @brief          : 云台总控类声明（YAW/PITCH 统一写法、支持分轴解耦）。
  * @date           : 2026/4/19
  ******************************************************************************
  * @attention      :
  * 1. 本版本保留现有"待机 -> 回零 -> 正常控制"的主流程，不改变总体使用方式；
  * 2. YAW 与 PITCH 的目标更新、回零控制、正常控制拆成独立函数，便于后续单独调试；
  * 3. YAW 是否由本板控制，由 USER_TASK_GIMBAL_YAW_LOCAL_CONTROL 决定；
  * 4. PITCH 默认允许 VT13/鼠标输入；如需临时锁零调试，可调用 Set_Pitch_Zero_Hold(true)。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef RBT_GIMBAL_H
#define RBT_GIMBAL_H

#include "rbt_gimbal_motor.h"
#include "rbt_yaw_limit_policy.h" // [2026-09-15] Gimbal与分配器共用反馈容差，避免两处安全门不一致。
#include "task_config.h"
#include "../../2_Module/IMU/DM_IMU/mod_DM_IMU.h"
#include "../../2_Module/IMU/Board_IMU/mod_Board_IMU.h"
#include "alg_PID.h"

/* PITCH 输入模式宏：
 * USER_GIMBAL_PITCH_INPUT_MODE_ABSOLUTE    : 严格对应式（摇杆中位=控制零点4°，上/下端点线性对应32°/-17°）
 * USER_GIMBAL_PITCH_INPUT_MODE_INCREMENTAL : 增量式（摇杆决定目标角增量，自动限幅）
 */
#define USER_GIMBAL_PITCH_INPUT_MODE_ABSOLUTE    0
#define USER_GIMBAL_PITCH_INPUT_MODE_INCREMENTAL 1
#ifndef USER_GIMBAL_PITCH_INPUT_MODE
/* [Pitch遥控器增量控制 2026-11-01] 默认由摇杆控制目标角增减，回中保持目标；73deg/s速率见rbt_gimbal.cpp。 */
#define USER_GIMBAL_PITCH_INPUT_MODE USER_GIMBAL_PITCH_INPUT_MODE_INCREMENTAL
#endif

/* PITCH 一拖四电流环调参区。
 * v45 标准串级 PID 控制（已验证收敛到 -10.70°，到位良好）：
 *   角度环 PID: angle_error → target_omega (dps)
 *   速度环 PID: (target_omega + FF) - measured_omega → target_current (raw)
 *   重力前馈:   feedback_angle → gravity_current (raw)
 *   最终输出:   target_current + gravity_current → motor (raw)
 *
 * 控制频率：TIM2@1kHz → div2分频 → 500Hz(2ms)，IMU同步刷新。
 * 串口日志50ms间隔仅是打印限流，与控制周期无关。
 *
 * v45 效果：收敛到 -10.70°（差 0.30°），到位性能良好。
 * v46(FF=0.6)回退：方向切换时电流突变±2000+ raw，运动严重抖动。
 * 根因：OMEGA_FF基于目标差分计算，目标变速时rate瞬时跳变，
 *   GAIN=0.6放大为±54dps→SPEED_KP放大为±2430raw，超出CURRENT_SLEW平滑能力。
 *   FF丝滑化需要改为基于滤波参考轨迹，而非简单提高GAIN。
 */
namespace Gimbal_Tune
{
/* [Small-yaw mechanical zero 2026-08-01]
 * Added the measured GM6020 mechanical coordinate in one place. The wrapped
 * encoder reading is -171.21 deg at mechanical center; top-view CCW/left is
 * positive and CW/right is negative. The underlying 6261 driver offset is not
 * changed by these application-layer calibration constants. */
constexpr float SMALL_YAW_ENCODER_CENTER_DEG = -81.7f;
constexpr float SMALL_YAW_MECHANICAL_RIGHT_LIMIT_DEG = -89.29f;
constexpr float SMALL_YAW_MECHANICAL_LEFT_LIMIT_DEG = 89.61f;
constexpr float SMALL_YAW_MECHANICAL_VALID_MARGIN_DEG = 3.00f;
constexpr float SMALL_YAW_SAFE_MIN_DEG = -80.00f;
constexpr float SMALL_YAW_SAFE_MAX_DEG = 80.00f;
/* [小YAW左右73度统一工作限位 2026-10-31]
 * 修改：按实机调试要求将正常目标和双YAW可达域统一为±73deg，已同步运行反馈容许到±77deg；
 * 机械有效范围±约89deg和紧急安全范围±80deg保持不变，以保留反馈校验及限位外启动回收能力。 */
constexpr float SMALL_YAW_TARGET_MIN_DEG = -73.00f;
constexpr float SMALL_YAW_TARGET_MAX_DEG = 73.00f;
/* [小YAW越界回收限位同步 2026-08-03]
 * 修改：回收目标位于正常边界内2deg，即±71deg；退出阈值为±72deg并保留1deg滞回。 */
constexpr float SMALL_YAW_RECOVERY_TARGET_INSET_DEG = 2.00f;
constexpr float SMALL_YAW_RECOVERY_POS_TARGET_DEG =
    SMALL_YAW_TARGET_MAX_DEG - SMALL_YAW_RECOVERY_TARGET_INSET_DEG;
constexpr float SMALL_YAW_RECOVERY_NEG_TARGET_DEG =
    SMALL_YAW_TARGET_MIN_DEG + SMALL_YAW_RECOVERY_TARGET_INSET_DEG;
constexpr float SMALL_YAW_RECOVERY_EXIT_ABS_DEG = 72.00f;
constexpr float SMALL_YAW_RECOVERY_SPEED_LIMIT_DPS = 30.00f;
constexpr float SMALL_YAW_RECOVERY_CURRENT_LIMIT_RAW = 3000.00f;
constexpr float SMALL_YAW_RECOVERY_CURRENT_SLEW_RAW_PER_CYCLE = 200.00f;
/* [小YAW惯性越界恢复宽限 2026-08-03]
 * 新增：进入越界恢复后允许150ms机械惯性衰减；期间仍只输出向内恢复命令，但不以0.5deg外移立即锁故障。 */
constexpr uint32_t SMALL_YAW_RECOVERY_INERTIA_GRACE_MS = 150U;
constexpr uint32_t SMALL_YAW_RECOVERY_TIMEOUT_MS = 4000U;
constexpr uint32_t SMALL_YAW_RECOVERY_PROGRESS_WINDOW_MS = 500U;
constexpr float SMALL_YAW_RECOVERY_MIN_PROGRESS_DEG = 0.50f;
constexpr float SMALL_YAW_RECOVERY_OUTWARD_FAULT_DEG = 0.50f;
constexpr uint8_t SMALL_YAW_RECOVERY_FAULT_NONE = 0U;
constexpr uint8_t SMALL_YAW_RECOVERY_FAULT_TIMEOUT = 1U;
constexpr uint8_t SMALL_YAW_RECOVERY_FAULT_NO_PROGRESS = 2U;
constexpr uint8_t SMALL_YAW_RECOVERY_FAULT_OUTWARD = 3U;
static_assert(SMALL_YAW_MECHANICAL_RIGHT_LIMIT_DEG < SMALL_YAW_SAFE_MIN_DEG,
              "Small-yaw right safety margin must remain inside the measured stop");
static_assert(SMALL_YAW_SAFE_MAX_DEG < SMALL_YAW_MECHANICAL_LEFT_LIMIT_DEG,
              "Small-yaw left safety margin must remain inside the measured stop");
static_assert(SMALL_YAW_TARGET_MIN_DEG >= SMALL_YAW_SAFE_MIN_DEG &&
              SMALL_YAW_TARGET_MAX_DEG <= SMALL_YAW_SAFE_MAX_DEG,
              "Small-yaw command range must remain inside the software safety range");
static_assert(SMALL_YAW_RECOVERY_NEG_TARGET_DEG > SMALL_YAW_TARGET_MIN_DEG &&
              SMALL_YAW_RECOVERY_POS_TARGET_DEG < SMALL_YAW_TARGET_MAX_DEG,
              "Small-yaw recovery targets must stay inside the normal command range");
static_assert(SMALL_YAW_RECOVERY_EXIT_ABS_DEG < SMALL_YAW_TARGET_MAX_DEG,
              "Small-yaw recovery exit must include hysteresis inside the target range");
/* [小YAW惯性宽限编译期约束 2026-08-03]
 * 新增：保证惯性宽限短于进度检查窗口和总超时，避免宽限配置意外屏蔽卡滞保护。 */
static_assert(SMALL_YAW_RECOVERY_INERTIA_GRACE_MS < SMALL_YAW_RECOVERY_PROGRESS_WINDOW_MS &&
              SMALL_YAW_RECOVERY_INERTIA_GRACE_MS < SMALL_YAW_RECOVERY_TIMEOUT_MS,
              "Small-yaw inertia grace must remain shorter than recovery supervision windows");

/* [Small-YAW 线性滑模 + STA 2026-11-26]
 * 正常闭环复用 PITCH 的 Class_Linear_STA；限位回收、待机、编译回退仍走原 P-P。
 * 不把回收也换成 STA：回收的语义是“只许向内 + 30dps 限速 + 3000raw 限流”，
 * 而 STA 输出的是电流，直接表达速度上限和不反向很别扭，保留 P-P 最稳。
 *
 * 首版参数依据（旧 P-P：角度 Kp=18dps/deg，速度 Kp=87.27raw/dps，死区3.44dps）：
 * - lambda=18：沿用旧角度环增益；
 * - boundary=3.5：约等于旧速度环死区，作为滑模面边界层；
 * - k1=300：按 1deg 误差时旧电流约 1271raw 反推 1271/sqrt(18)≈300；
 * - k2=0：旧环没有积分，先不上 z；确认稳定后再按静差加 30~90raw/s；
 * - z_max=2000、c_max=12000：两者之和 14000 < 15000，给总限幅留余量；
 * - target_rate_limit=700：覆盖 1.3deg/2ms 的目标斜坡（650dps）并留少量余量，避免正常斜坡被裁。
 * 注意 STA 边界层内是 c=(k1/phi)*s*sqrt(|s|)，不是线性 k1/phi；零点附近很软，
 * 中段才按 sqrt(|s|) 长，调参务必按这条曲线看（见 YAW_LINEAR_STA.md）。
 */
constexpr bool  YAW_USE_LINEAR_STA            = true;
constexpr float YAW_STA_LAMBDA                = 31.7f;   // 位置误差→速度
constexpr float YAW_STA_K1                    = 371.0f;  // raw/sqrt(deg/s)
constexpr float YAW_STA_K2                    = 137.0f;    // raw/s，首版0
constexpr float YAW_STA_BOUNDARY_DPS          = 4.5f;    // deg/s，边界层
constexpr float YAW_STA_Z_MAX_RAW             = 3700.0f;
constexpr float YAW_STA_CORRECTION_MAX_RAW    = 11000.0f;
constexpr float YAW_STA_TARGET_RATE_LIMIT_DPS = 700.0f;  // deg/s
/* [2026-11-26] STA 的输出限幅/斜率不在这里另立一套：
 * Class_Gimbal::Init 组装 LinearSTAConfig 时直接填 YAW_CURRENT_LIMIT_RAW_DM 和
 * YAW_CURRENT_SLEW_RAW_PER_CYCLE_DM / GIMBAL_DT，避免正常 P-P 与 STA 两处限幅漂移。 */

constexpr float PITCH_CURRENT_RAW_MAX = 16384.0f;  // 一拖四电流环原始满量程

/* PITCH 统一角度坐标（单位 deg）：
 * - 目标限位：VT13/自瞄/普通目标只能到这里，已经是可用工作范围；
 * - 反馈标定限位：IMU 映射的标定上下端点，不再把它当作目标限位；
 * - 控制零点：IMU 接管后的中位目标，VT13 中位也映射到这里。
 * 若后续重新标定，只优先改这 5 个值。
 */
constexpr float PITCH_CONTROL_ZERO_DEG = 0.00f;
constexpr float PITCH_TARGET_MIN_DEG = -21.00f;
constexpr float PITCH_TARGET_MAX_DEG = 31.70f; // 机械上限约32度，软件目标上限按实机要求设置。
constexpr float PITCH_FEEDBACK_MIN_DEG = -22.00f;
constexpr float PITCH_FEEDBACK_MAX_DEG = 47.00f;
constexpr float PITCH_FEEDBACK_OVERTRAVEL_DEG = 2.00f;
constexpr float PITCH_FEEDBACK_CLAMP_MIN_DEG = -45.00f; // [2026-10-09] 反馈下限由-24扩至-45度，覆盖正常低头启动位置；目标限位和映射标定端点不变。
constexpr float PITCH_FEEDBACK_CLAMP_MAX_DEG = PITCH_FEEDBACK_MAX_DEG + PITCH_FEEDBACK_OVERTRAVEL_DEG;

/* Board_IMU/MEKF 姿态合理性保护 */
constexpr float PITCH_BOARD_IMU_VALID_MIN_DEG = -45.0f;
constexpr float PITCH_BOARD_IMU_VALID_MAX_DEG = 60.0f;

/* 2026-11-14：新重力候选模型，theta为反馈角度直接转弧度。
 * gravity = 2150*cos(theta) - 1300*sin(theta)，单位为指令raw。
 * 来自动态日志拟合，仍需静止保持验证；不叠加旧2100常量。
 */
constexpr float PITCH_GRAVITY_SIN_RAW = -1300.0f;
constexpr float PITCH_GRAVITY_COS_RAW = 2150.0f;
// Linear surface + STA first trial (degrees, deg/s, COMMAND raw).
// false restores the existing normal cascade PID; startup/home are independent.
constexpr bool PITCH_USE_LINEAR_STA = true;
constexpr float PITCH_STA_LAMBDA = 17.0f;           // 1/s，位置误差转纠偏速度
constexpr float PITCH_STA_K1 = 217.3f;             // raw/sqrt(deg/s)，即时修正
constexpr float PITCH_STA_K2 = 90.0f;             // raw/s，补偿变化率
constexpr float PITCH_STA_BOUNDARY_DPS = 3.0f;     // deg/s，边界层
constexpr float PITCH_STA_Z_MAX_RAW = 2100.0f;
constexpr float PITCH_STA_CORRECTION_MAX_RAW = 2100.0f;
// 仅限制位置目标差分速度；合成速度lambda*e+omega_d不受此限幅。
constexpr float PITCH_STA_TARGET_RATE_LIMIT_DPS = 371.0f;

constexpr float PITCH_CURRENT_FF_RAW = 0.0f;           // 开环电流前馈偏置，默认0

/* 以下角度/速度 PID 和旧目标差分前馈参数仅在 PITCH_USE_LINEAR_STA=false 时使用。
 * v45 外环：角度误差 → 目标角速度 (dps)
 * KP=25：v45大幅增强。0.7°误差P=17.5dps(v44=11.2)，配合I=-10→净电流-299raw
 * KI=12.0：v45提升50%。积分累积15.6dps/s(v44=10.4)，0.5s内突破摩擦
 * KD=0.3：v40不变（微分先行，2°误差50dps速度时提供-15dps阻尼）
 * I_SEPARATE=5.0：v41不变，-11°处积分可激活
 * I_MAX=20：v45增大。0.5s稳态最大力(-17.5-20)*45+875=-875raw远超摩擦
 */
constexpr float PITCH_ANGLE_KP = 17.0f;        // v键鼠：降低外环过强推力，减少鼠标增量控制卡顿/波动
constexpr float PITCH_ANGLE_KI = 7.0f;         // v键鼠：降低积分累积，避免小目标脉冲后粘滞反打
constexpr float PITCH_ANGLE_KD = 0.37f;         // 微分阻尼 (dps·s/deg)，微分先行
constexpr float PITCH_ANGLE_I_MAX = 20.0f;     // v键鼠：限制积分对低速鼠标控制的影响
constexpr float PITCH_ANGLE_OUT_MAX = 371.0f;  // [2026-10-09] 角度环输出上限由80提高至150 dps，增加大误差起动出力；PID增益与积分参数不变。
constexpr float PITCH_ANGLE_DEADBAND = 0.05f; // 角度死区 (deg)
constexpr float PITCH_ANGLE_I_SEPARATE = 5.0f; // v41：扩大到5°，-11°处积分可激活

/* [Pitch PID第一轮 2026-10-27] 内环：速度误差 → 电流(raw)。
 * IMU反馈切换后已实机稳定；本轮日志上行速度误差约59dps，先将KP由40小步提高到50。
 * 提高同一速度误差的纠偏出力；角度PID、速度KI/KD、死区、补偿及输出限制保持不变。
 * 仍需实机比较跟随误差、换向与过冲；纯P不能独立消除补偿不足造成的稳态误差。
 */
constexpr float PITCH_SPEED_KP = 31.7f;        //
constexpr float PITCH_SPEED_KI = 11.11f;         //
constexpr float PITCH_SPEED_KD = 0.0f;         // 不用
constexpr float PITCH_SPEED_I_MAX = 2100.0f;   // 速度积分限幅 (raw)
constexpr float PITCH_SPEED_OUT_MAX = 12000.0f; // 速度环最大输出电流 (raw)
constexpr float PITCH_SPEED_DEADBAND = 1.5f;   // v键鼠：小速度噪声不再频繁驱动电流翻转

/* 目标角速度前馈：来自目标角变化率，叠加到速度环目标端。
 * GAIN=0.3：目标变化时内环提前响应，减少角度环滞后。
 * RATE_LIMIT=55：限制FF rate幅值，防止目标跳变时FF冲击过大。
 * 注意：简单提高GAIN会导致方向切换时电流突变（v46=0.6失败），
 *   丝滑化需改为基于滤波参考轨迹的FF，而非提高差分FF增益。
 */
constexpr float PITCH_OMEGA_FF_GAIN = 0.15f;  // v键鼠：降低目标差分前馈脉冲，改善鼠标控制连贯性
constexpr float PITCH_TARGET_RATE_LIMIT_DPS = 45.0f; // v键鼠：限制鼠标目标脉冲前馈幅度

/* [Pitch IMU速度反馈 2026-10-27] 正常速度环接入上层滤波后的IMU角速度。
 * 板载陀螺低通系数见mod_Board_IMU.h的BOARD_IMU_MEKF_GYRO_FILTER_ALPHA；
 * 删除原角度差分的2400变化率限制与0.12二次低通参数，避免误调已退出控制的旧链路。
 */
/* 速度测量噪声门限：低于此值的滤波后测量速度视为零，再送入速度PID。
 * [Pitch IMU速度反馈 2026-10-27] 继续保留0以关闭此门限，噪声处理使用IMU输入低通与原速度PID死区。
 */
constexpr float PITCH_SPEED_MEAS_NOISE_GATE_DPS = 0.0f;

/* 最终输出保护 */
constexpr float PITCH_CURRENT_LIMIT_RAW = 12000.0f;       // 总电流硬限 (raw)
constexpr float PITCH_CURRENT_SLEW_RAW_PER_S = 150000.0f; // v键鼠：限制电流跳变，减少体感卡顿
}

namespace Gimbal_Fixed
{
constexpr float PITCH_GRAVITY_MIN_RAW = 0.0f;
constexpr float PITCH_GRAVITY_MAX_RAW = 3600.0f;

constexpr float PITCH_ERROR_DEADBAND_DEG = 0.10f;
constexpr float PITCH_SPEED_ERROR_DEADBAND_DPS = 0.0f; // 速度环死区固定为0，避免小速度误差无响应
constexpr float PITCH_RATE_FILTER_ALPHA = 0.45f; // 保留给上层/旧调试使用，正常闭环速度滤波在电机模块内完成
constexpr float PITCH_TARGET_RATE_FILTER_ALPHA = 0.10f; // v12：目标速度前馈更平顺，降低上下摆动
constexpr float PITCH_TARGET_DELTA_LIMIT_DEG = 0.58f; // 目标角变化推算前馈速度时的单周期保护

/* v10：不要在 raw 电流端再额外叠加静摩擦/冲击补偿。
 * 低速静差交给角度 PI；外力高速扰动交给速度环和外部速度阻尼。
 */
constexpr float PITCH_SPEED_I_OUT_MAX_RAW = 2500.0f;   // 速度环积分输出固定限幅，不作为日常调参项

constexpr float PITCH_TARGET_SAFE_MARGIN_DEG = 0.00f; // v15：目标上下限本身就是工作限位，不再二次缩小映射范围
/* v15：删除 raw_current 级位置软限位电流，避免某个角度突然变一档力。
 * 限位只通过 target_omega 连续降额处理，因此这里不再保留 SOFT_LIMIT 电流参数。
 */
constexpr float PITCH_LIMIT_SLOW_ZONE_DEG = 4.00f;      // v15：目标接近限位时，朝限位外的目标速度连续降额
constexpr float PITCH_LIMIT_OUTWARD_MIN_SCALE = 0.34f; // v26：限位附近保留更多抗扰，帮助上下限位到位

constexpr float PITCH_HOME_CURRENT_LIMIT_RAW = 2600.0f;
constexpr float PITCH_HOME_PD_KP_RAW_PER_DEG = 260.0f;
constexpr float PITCH_HOME_PD_KD_RAW_PER_DPS = 28.0f;
constexpr uint32_t PITCH_EXIT_STANDBY_SETTLE_MS = 350U;
constexpr float PITCH_STARTUP_DAMPING_RAW_PER_DPS = 32.0f;
constexpr float PITCH_STARTUP_CURRENT_LIMIT_RAW = 900.0f;

constexpr float PITCH_ZERO_HOLD_KP_RAW_PER_DEG = 300.0f;
constexpr float PITCH_ZERO_HOLD_KD_RAW_PER_DPS = 24.0f;
constexpr float PITCH_ZERO_HOLD_MAX_CURRENT_RAW = 4200.0f;
constexpr float PITCH_ZERO_HOLD_DEADBAND_DEG = 0.18f;
constexpr float PITCH_ZERO_HOLD_DEADBAND_DPS = 4.0f;
}


class Class_Gimbal
{
public:
    enum Enum_Imu_Source
    {
        Imu_Source_None = USER_TASK_GIMBAL_IMU_SOURCE_NONE,
        Imu_Source_DM = USER_TASK_GIMBAL_IMU_SOURCE_DM,
        Imu_Source_Board = USER_TASK_GIMBAL_IMU_SOURCE_BOARD,
    };

    void Init(CAN_HandleTypeDef *hcan_yaw, CAN_HandleTypeDef *hcan_pitch, Class_DM_IMU *dm_imu, Class_Board_IMU *board_imu);
    void Set_Imu_Source(Enum_Imu_Source imu_source);
    void Set_Imu_Feedback_Enable(bool enable);
    void Set_Yaw_Imu_Source(Enum_Imu_Source imu_source);
    void Set_Pitch_Imu_Source(Enum_Imu_Source imu_source);
    void Set_Yaw_Imu_Feedback_Enable(bool enable);
    void Set_Pitch_Imu_Feedback_Enable(bool enable);
    void TIM_Calculate_PeriodElapsedCallback();
    void Set_Standby_Mode(bool standby_mode);
    void Reset_Pitch_Soft_Home();
    void Start_Pitch_Soft_Home();
    void Set_Pitch_Zero_Hold(bool enable);
    void Set_Pitch_Encoder_Zero_Deg(float zero_deg);
    /* [双YAW小目标请求缓存 2026-08-02]
     * 新增：Robot层只能提交请求、有效位和同步序号；真正写Target_Yaw仍由Gimbal安全门决定。 */
    void Set_Dual_Yaw_Small_Target_Request(bool ownership_enable,
                                           bool request_valid,
                                           float target_deg,
                                            uint32_t resync_seq,
                                            float relative_rate_ff_dps = 0.0f);

    inline float Get_Target_Yaw() const { return Target_Yaw; }
    inline float Get_Target_Pitch() const { return Target_Pitch; }
    /* [Small-yaw mechanical zero 2026-08-01]
     * Kept the legacy getter for existing debug packets, but it now reports the
     * fixed measured center instead of an invalid power-on sample. */
    inline float Get_Angle_Compensate() const { return Small_Yaw_Encoder_Center_Deg; }
    inline float Get_Pitch_Command_Angle() const { return Pitch_Current_Command; }
    inline float Get_Pitch_Gravity_Torque() const { return Pitch_Gravity_Torque; }
    inline const float *Get_Output_Quaternion_For_PC() const { return Output_Quaternion; }
    inline float Get_Output_Yaw_For_PC() const { return Output_Yaw_For_PC; }
    inline float Get_Output_Pitch_For_PC() const { return Output_Pitch_For_PC; }
    inline float Get_Debug_Yaw_Feedback_Deg() const { return Debug_Yaw_Feedback_Deg; }
    /* [Small-YAW STA 2026-11-26] 串口/CLion 用的当前控制速度反馈（默认编码器滤波转速；
     * YAW IMU 模式下与 Get_Yaw_Feedback_Dps 同源），不要再用 PID_Yaw_In.Get_Now()。 */
    inline float Get_Debug_Yaw_Feedback_Dps() const { return Get_Yaw_Feedback_Dps(); }
    inline float Get_Debug_Pitch_Feedback_Deg() const { return Debug_Pitch_Feedback_Deg; }
    inline float Get_Debug_Pitch_Feedback_Dps() const { return Debug_Pitch_Feedback_Dps; }
    inline float Get_Debug_Yaw_Target_Speed() const { return Debug_Yaw_Target_Speed; }
    inline float Get_Debug_Pitch_Target_Speed() const { return Debug_Pitch_Target_Speed; }
    inline float Get_Debug_Yaw_Current_Cmd() const { return Debug_Yaw_Current_Command; }
    // Read together under the telemetry critical section; cleared outside STA.
    inline const LinearSTADebug &Get_Debug_Yaw_STA() const { return Debug_Yaw_STA_Snapshot; }
    inline uint32_t Get_Debug_Yaw_State() const
    {
        // Independent bits: standby, homing, recovery, fault, feedback ready,
        // synchronized, output allowed, STA active, output compiled in, target armed.
        uint32_t state = (Standby_Mode ? 1U : 0U) |
            (Homing_Active ? 2U : 0U) |
            (Small_Yaw_Recovery_Active ? 4U : 0U) |
            (Small_Yaw_Recovery_Fault ? 8U : 0U) |
            (Small_Yaw_Feedback_Ready ? 16U : 0U) |
            (Small_Yaw_Control_Synchronized ? 32U : 0U) |
            (Small_Yaw_Output_Allowed ? 64U : 0U) |
            ((Debug_Yaw_STA_Snapshot.flags & LinearSTADebug::Active) ? 128U : 0U) |
            (Dual_Yaw_Target_Override_Armed ? 512U : 0U);
#if USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL && USER_TASK_ENABLE_MOTOR_OUTPUT && USER_TASK_ENABLE_MOTOR_YAW_6020
        state |= 256U;
#endif
        return state;
    }
    inline float Get_Debug_Pitch_Current_Cmd() const { return Debug_Pitch_Current_Command; }
    inline float Get_Debug_Yaw_Encoder_Deg() const { return Debug_Yaw_Encoder_Deg; }
    inline float Get_Debug_Pitch_Encoder_Deg() const { return Debug_Pitch_Encoder_Deg; }
    inline float Get_Debug_Pitch_Raw_Encoder_Deg() const { return Debug_Pitch_Raw_Encoder_Deg; }
    inline float Get_Debug_Imu_Yaw_Rel_Deg() const { return Debug_Imu_Yaw_Rel_Deg; }
    inline float Get_Debug_Imu_Pitch_Rel_Deg() const { return Debug_Imu_Pitch_Rel_Deg; }
    inline float Get_Debug_Yaw_Home_Target() const { return Debug_Yaw_Home_Target; }
    inline float Get_Debug_Pitch_Home_Target() const { return Debug_Pitch_Home_Target; }
    inline bool Get_Standby_Mode() const { return Standby_Mode; }
    inline bool Get_Control_Unlock() const { return Control_Unlock; }
    inline bool Get_Homing_Active() const { return Homing_Active; }
    inline bool Get_Use_Imu_Control() const { return Use_Imu_Control; }
    inline bool Get_Use_Yaw_Imu_Control() const { return Use_Yaw_Imu_Control; }
    inline bool Get_Use_Pitch_Imu_Control() const { return Use_Pitch_Imu_Control; }
    inline bool Get_Yaw_Imu_Ready() const { return Is_Yaw_Imu_Ready(); }
    inline bool Get_Pitch_Imu_Ready() const { return Is_Pitch_Imu_Ready(); }
    inline bool Get_Imu_Feedback_Enable() const { return Imu_Feedback_Enabled; }
    inline Enum_Imu_Source Get_Imu_Source() const { return Active_Imu_Source; }
    inline bool Get_Yaw_Imu_Feedback_Enable() const { return Yaw_Imu_Feedback_Enabled; }
    inline bool Get_Pitch_Imu_Feedback_Enable() const { return Pitch_Imu_Feedback_Enabled; }
    inline Enum_Imu_Source Get_Yaw_Imu_Source() const { return Yaw_Imu_Source; }
    inline Enum_Imu_Source Get_Pitch_Imu_Source() const { return Pitch_Imu_Source; }
    inline float Get_Board_Imu_Yaw_Filtered_Deg() const { return (Board_IMU_Device != nullptr) ? Board_IMU_Device->Get_Control_Yaw_Filtered_Deg() : 0.0f; }
    inline float Get_Board_Imu_Pitch_Filtered_Deg() const { return (Board_IMU_Device != nullptr) ? Board_IMU_Device->Get_Control_Pitch_Filtered_Deg() : 0.0f; }
    inline float Get_Debug_Pitch_Imu_Raw_Deg() const { return Debug_Pitch_Imu_Raw_Deg; }
    inline float Get_Debug_Pitch_Imu_Map_Deg() const { return Debug_Pitch_Imu_Map_Deg; }
    inline float Get_Debug_Pitch_Imu_Rate_Dps() const { return Debug_Pitch_Imu_Rate_Dps; }
    inline float Get_Debug_Pitch_Feedback_Source() const { return Debug_Pitch_Feedback_Source; }
    inline bool Get_Yaw_Local_Control_Enable() const { return (USER_TASK_GIMBAL_YAW_LOCAL_CONTROL != 0); }
    inline bool Get_Pitch_Zero_Hold_Enable() const { return Pitch_Force_Zero_Hold; }
    inline float Get_Pitch_Encoder_Zero_Deg() const { return Pitch_Encoder_Zero_Deg; }

    /* [双YAW小YAW接管接口 2026-08-02]
     * 修改：除原有安全状态外，公开同步确认和实际接管状态，供分配器完成请求/确认握手。 */
    inline float Get_Small_Yaw_Rel_Deg() const { return Small_Yaw_Rel_Deg; }
    inline bool Get_Small_Yaw_Feedback_Ready() const { return Small_Yaw_Feedback_Ready; }
    inline bool Get_Small_Yaw_Recovery_Active() const { return Small_Yaw_Recovery_Active; }
    inline bool Get_Small_Yaw_Recovery_Fault() const { return Small_Yaw_Recovery_Fault; }
    inline bool Get_Small_Yaw_Startup_Angle_Valid() const { return Small_Yaw_Startup_Angle_Valid; }
    inline bool Get_Small_Yaw_Control_Synchronized() const { return Small_Yaw_Control_Synchronized; }
    inline bool Get_Dual_Yaw_Target_Override_Armed() const { return Dual_Yaw_Target_Override_Armed; }
    inline uint32_t Get_Dual_Yaw_Target_Ack_Seq() const { return Dual_Yaw_Target_Ack_Seq; }

    /* 电机对象：保持原有公开方式，兼容旧代码 */
    Class_Gimbal_Yaw_Motor Yaw_Motor;
    Class_Gimbal_Pitch_Motor Pitch_Motor;

    /* PID 对象：保持原有公开方式，兼容旧代码 */
    Class_PID PID_Yaw_Out;
    Class_PID PID_Yaw_In;

    /* 输入量：由交互层写入 */
    bool Key_Mode_Enable = false;
    bool Cruise_Pitch_Enable = false;
    int8_t Cruise_Pitch_Direction = 1; // +1向上，-1向下。
    bool AutoAim_Enable = false;
    bool AutoAim_Received = false;
    float AutoAim_Yaw = 0.0f;
    float AutoAim_Pitch = 0.0f;
    float Manual_Yaw_Input = 0.0f;
    float Manual_Pitch_Input = 0.0f;
    int16_t Mouse_X = 0;
    int16_t Mouse_Y = 0;

private:
    CAN_HandleTypeDef *CAN_Yaw = nullptr;
    CAN_HandleTypeDef *CAN_Pitch = nullptr;
    Class_DM_IMU *DM_IMU_Device = nullptr;
    Class_Board_IMU *Board_IMU_Device = nullptr;
    Enum_Imu_Source Active_Imu_Source = Imu_Source_None; /* 兼容旧接口，默认镜像到 PITCH 侧源 */
    Enum_Imu_Source Yaw_Imu_Source = static_cast<Enum_Imu_Source>(USER_TASK_GIMBAL_YAW_IMU_SOURCE_DEFAULT);
    Enum_Imu_Source Pitch_Imu_Source = static_cast<Enum_Imu_Source>(USER_TASK_GIMBAL_PITCH_IMU_SOURCE_DEFAULT);
    bool Imu_Feedback_Enabled = (USER_TASK_ENABLE_GIMBAL_IMU_FEEDBACK != 0); /* 兼容旧接口，默认镜像到任一轴启用状态 */
    bool Yaw_Imu_Feedback_Enabled = (USER_TASK_ENABLE_GIMBAL_YAW_IMU_FEEDBACK != 0);
    bool Pitch_Imu_Feedback_Enabled = (USER_TASK_ENABLE_GIMBAL_PITCH_IMU_FEEDBACK != 0);

    bool Standby_Mode = true;
    bool Pitch_Soft_Home_Active = false;
    bool Homing_Active = false;
    bool Use_Imu_Control = false;          /* 兼容旧接口：任一轴启用 IMU 即置 true */
    bool Use_Yaw_Imu_Control = false;
    bool Use_Pitch_Imu_Control = false;
    bool Pitch_Force_Zero_Hold = false;

    /* [Small-yaw mechanical zero 2026-08-01]
     * Fixed application-layer center; do not replace it with a value captured
     * before the first 0x205 feedback frame. */
    const float Small_Yaw_Encoder_Center_Deg = Gimbal_Tune::SMALL_YAW_ENCODER_CENTER_DEG;
    float Target_Yaw = 0.0f;
    float Target_Pitch = 0.0f;
    float Pitch_Current_Command = 0.0f;
    float Pitch_Gravity_Torque = 0.0f;
    float Pitch_Encoder_Zero_Deg = 231.55f;
    float Output_Quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float Output_Yaw_For_PC = 0.0f;
    float Output_Pitch_For_PC = 0.0f;
    float Last_Pitch_Feedback = 0.0f;
    float IMU_Yaw_Zero = 0.0f;
    float IMU_Pitch_Zero = 0.0f;
    uint32_t Exit_Standby_Tick = 0U;
    uint32_t Home_Stable_Tick = 0U;
    bool Control_Unlock = false;

    /* 调试量 */
    /* [Small-yaw diagnostics 2026-08-01]
     * Added direct CLion-watch variables for zero, direction, margins, feedback
     * freshness and output gating. Zero_Valid means the mapped angle is inside
     * the measured mechanical envelope; it is not an automatic calibration. */
    float Small_Yaw_Encoder_Absolute_Deg = 0.0f;
    float Small_Yaw_Rel_Deg = 0.0f;
    const float Small_Yaw_Safe_Min_Deg = Gimbal_Tune::SMALL_YAW_SAFE_MIN_DEG;
    const float Small_Yaw_Safe_Max_Deg = Gimbal_Tune::SMALL_YAW_SAFE_MAX_DEG;
    float Small_Yaw_Mechanical_Margin_Deg = 0.0f;
    float Small_Yaw_Safe_Margin_Deg = 0.0f;
    uint32_t Small_Yaw_Feedback_Age_Ms = 0xFFFFFFFFU;
    bool Small_Yaw_Zero_Valid = false;
    bool Small_Yaw_Feedback_Ready = false;
    bool Small_Yaw_Control_Synchronized = false;
    bool Small_Yaw_Inside_Safe_Range = false;
    bool Small_Yaw_Startup_Angle_Valid = false;
    // [2026-09-15] 未同步时须在±73；运行中反馈容许到±77，目标始终仍被夹在±73。
    bool Small_Yaw_Running_Range_Valid = false;
    uint32_t Small_Yaw_Recovery_Enter_Count = 0U; // 真正进入越界恢复的次数，不是CLion采样次数。
    // [Pitch启动分段诊断 2026-09-15] 0正常、1待机、2未Enable、3无新鲜0x301、4IMU未就绪、5回零、6启动缓冲、7输出宏关闭。
    uint8_t Pitch_Startup_Block_Reason = 1U;
    bool Pitch_Feedback_Ready = false; // 0x301和选用的IMU均就绪。
    uint32_t Pitch_First_Enable_Tick = 0xFFFFFFFFU; // 首次软件Enable，系统ms；全F表示未发生。
    uint32_t Pitch_First_Feedback_Ready_Tick = 0xFFFFFFFFU; // 首次完整反馈就绪，系统ms。
    uint32_t Pitch_First_Control_Tick = 0xFFFFFFFFU; // 首次进入正常闭环（已过350ms缓冲），系统ms。
    bool Small_Yaw_Limit_Cutoff_Active = true;
    /* [双YAW小目标接管诊断量 2026-08-02]
     * 新增：以下变量均可直接加入CLion实时监测，不需要调用函数。
     * Block_Reason：0=无阻断，1=接管关闭，2=请求无效，3=等待零电流同步，4=云台安全状态阻断。 */
    bool Dual_Yaw_Target_Override_Enable = false; // true=Target_Yaw所有权属于双YAW；即使请求失效也不退回旧摇杆积分。
    bool Dual_Yaw_Target_Request_Valid = false;   // 分配器本周期请求是否具备有效坐标和反馈。
    bool Dual_Yaw_Target_Override_Armed = false;  // 同步序号已确认且本周期已实际应用双YAW目标。
    bool Dual_Yaw_Target_Resync_Pending = false;  // 新序号到达，等待当前角同步和完整零电流周期。
    bool Small_Yaw_Output_Allowed = false;        // 小YAW本周期是否真正通过所有安全门并允许输出电流。
    uint8_t Dual_Yaw_Target_Override_Block_Reason = 1U; // 当前未接管原因，取值见上方说明。
    float Dual_Yaw_Target_Request_Deg = 0.0f;     // 分配器提交的小YAW相对目标，单位deg，范围[-73,+73]。
    float Dual_Yaw_Target_Applied_Deg = 0.0f;     // Gimbal最终采用的Target_Yaw，包含恢复优先级，单位deg。
    float Dual_Yaw_Target_Rate_Request_Dps = 0.0f; // [2026-11-04] 枪口目标速度-大YAW实测速度。
    float Dual_Yaw_Target_Rate_Applied_Dps = 0.0f; // P-P 分支实际叠加的速度前馈；STA 分支用内部 goal_rate，此处保持0。
    uint32_t Dual_Yaw_Target_Resync_Seq = 0U;     // 分配器请求的最新坐标同步序号。
    uint32_t Dual_Yaw_Target_Ack_Seq = 0U;        // Gimbal已完成零电流同步的确认序号。
    uint32_t Dual_Yaw_Target_Takeover_Count = 0U; // 从未接管进入Armed的累计次数。
    uint32_t Dual_Yaw_Target_Rebase_Count = 0U;   // 因新序号而把Target_Yaw重建到当前反馈的累计次数。
    /* [Small-yaw out-of-range recovery 2026-08-01]
     * Added direct CLion-watch state. Fault codes: 0=none, 1=timeout,
     * 2=no progress in 500 ms, 3=movement became outward. */
    bool Small_Yaw_Recovery_Active = false;
    bool Small_Yaw_Recovery_Fault = false;
    uint8_t Small_Yaw_Recovery_Fault_Code = Gimbal_Tune::SMALL_YAW_RECOVERY_FAULT_NONE;
    float Small_Yaw_Recovery_Target_Deg = 0.0f;
    float Small_Yaw_Recovery_Start_Abs_Deg = 0.0f;
    float Small_Yaw_Recovery_Progress_Deg = 0.0f;
    float Small_Yaw_Recovery_Best_Abs_Deg = 0.0f;
    float Small_Yaw_Recovery_Checkpoint_Abs_Deg = 0.0f;
    uint32_t Small_Yaw_Recovery_Start_Tick = 0U;
    uint32_t Small_Yaw_Recovery_Last_Check_Tick = 0U;
    uint32_t Small_Yaw_Recovery_Age_Ms = 0U;
    bool Dual_Yaw_Target_Override_Armed_Last = false; // 内部：统计接管上升沿，不作为控制输入。
    float Debug_Yaw_Feedback_Deg = 0.0f;
    float Debug_Pitch_Feedback_Deg = 0.0f;
    float Debug_Pitch_Feedback_Dps = 0.0f;
    float Debug_Yaw_Target_Speed = 0.0f;
    float Debug_Pitch_Target_Speed = 0.0f;
    float Debug_Yaw_Current_Command = 0.0f;
    float Last_Yaw_Output_Current = 0.0f;
    /* [Small-YAW STA 2026-11-26] 供 CLion 直接监视；P-P/回收/待机时清零。
     * 正常 STA 周期：s 应满足 s = lambda*Target_Yaw 误差 + goal_rate - 反馈速度；
     * correction 是 sqrt 即时项，compensation 是慢积分项，requested 是限幅前请求。 */
    float Debug_Yaw_STA_S = 0.0f;
    float Debug_Yaw_STA_Q = 0.0f;
    float Debug_Yaw_STA_Correction = 0.0f;
    float Debug_Yaw_STA_Compensation = 0.0f;
    float Debug_Yaw_STA_Requested = 0.0f;
    float Debug_Yaw_STA_Output = 0.0f;
    uint32_t Debug_Yaw_STA_Flags = 0U;
    LinearSTADebug Debug_Yaw_STA_Snapshot{};
    float Debug_Pitch_Current_Command = 0.0f;
    float Debug_Yaw_Encoder_Deg = 0.0f;
    float Debug_Pitch_Encoder_Deg = 0.0f;
    float Debug_Pitch_Raw_Encoder_Deg = 0.0f;
    float Debug_Imu_Yaw_Rel_Deg = 0.0f;
    float Debug_Imu_Pitch_Rel_Deg = 0.0f;
    float Debug_Pitch_Imu_Raw_Deg = 0.0f;
    float Debug_Pitch_Imu_Map_Deg = 0.0f;
    float Debug_Pitch_Imu_Rate_Dps = 0.0f;
    float Debug_Pitch_Feedback_Source = 0.0f;
    float Debug_Yaw_Home_Target = 0.0f;
    float Debug_Pitch_Home_Target = 0.0f;

    /* 滤波器 */
    Class_Filter_LowPass Yaw_Current_Filter;

    /* 基础工具函数 */
    float Clamp_Float(float value, float min_value, float max_value) const;
    float Wrap_Deg(float deg) const;
    float Apply_Deadband(float value, float deadband) const;
    float Move_Towards(float current, float target, float step) const;
    float Shape_Expo(float value, float expo) const;

    /* 反馈相关 */
    bool Is_Feedback_Ready() const;
    bool Is_Yaw_Feedback_Ready() const;
    bool Is_Pitch_Feedback_Ready() const;
    float Get_Yaw_Encoder_Feedback_Deg() const;
    float Get_Pitch_Encoder_Feedback_Deg() const;
    float Get_Yaw_Feedback_Deg() const;
    float Get_Yaw_Feedback_Dps() const;
    float Get_Pitch_Feedback_Deg() const;
    float Get_Pitch_Feedback_Dps();
    float Get_Imu_Yaw_Rel_Deg() const;
    float Get_Imu_Pitch_Rel_Deg() const;
    float Get_Pitch_Imu_Raw_Deg() const;
    float Get_Pitch_Imu_Rate_Raw_Dps() const;
    bool Is_Imu_Ready() const;
    bool Is_Yaw_Imu_Ready() const;
    bool Is_Pitch_Imu_Ready() const;
    bool Should_Use_Yaw_Imu_Control() const;
    bool Should_Use_Pitch_Imu_Control() const;
    void Refresh_Imu_Control_State();
    void Sync_Pitch_Control_To_Feedback();
    void Update_Board_Imu_Ctrl_Filter();
    bool Is_Home_Reached(float yaw_deg, float pitch_deg) const;
    void Capture_Imu_Zero();
    void Sync_Target_To_Feedback();

    /* 统一拆分后的目标更新 */
    void Update_Target_From_Input();
    void Update_Target_Yaw_From_Input();
    void Update_Target_Pitch_From_Input();

    /* 统一拆分后的控制逻辑 */
    void Reset_All_Loops();
    void Stop_All_Output();
    void Control_Yaw_Homing();
    void Control_Pitch_Homing();
    void Control_Yaw_Normal(float yaw_feedback_deg);
    void Control_Pitch_Normal(float pitch_feedback_deg, float pitch_feedback_dps);

    void Update_Output_For_PC();
};

#endif // C_BOARD_RBT_GIMBAL_H
