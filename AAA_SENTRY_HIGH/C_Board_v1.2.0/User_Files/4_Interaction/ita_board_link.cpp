/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : ita_board_link.cpp
  * @brief          : CAN2 板间通信协议与上板链路管理类实现。
  * @author         : CHAOS
  * @date           : 2026/4/24
  * @version        : v1.2
  ******************************************************************************
  * @attention      :
  * 0. [双YAW改进 2026-07-31] 修复旧注释：实际 CAN 句柄由 ita_robot.cpp 传入 hcan2。
  * 1. 上板周期下发 1 帧 8 字节控制量给下板；当 VT13 / DR16 均离线时，
  *    自动下发“待机空帧”，防止下板维持旧命令。
  * 2. [双YAW板间协议 2026-08-01] 下板回传统一接收0x311裁判基础数据、0x315大YAW状态和0x316弹速。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "ita_board_link.h"
#include "task_config.h"
#include "mod_referee.h"
#include "mod_remote_DR16.h"
#include "mod_remote_VT13.h"
#include "../2_Module/IMU/Board_IMU/mod_Board_IMU.h"
#include "../2_Module/IMU/DM_IMU/mod_DM_IMU.h"
#include "mod_nuc_navigation.h"
#include "rbt_gimbal.h"
#include <cstring>
#include <cmath>

Struct_BoardLink_Debug_Info BoardLink_Debug_Info = {};

namespace
{
    /*
     * VT13 手册通道范围：最小 364，中位 1024，最大 1684。
     * 这里才是真正的“遥控器原始值 -> -1.0f ~ 1.0f”归一化：
     *   norm = (raw - 1024) / 660
     * 之后再把 norm * 100 存入 int8_t，用 1 个 CAN 字节传输。
     */
    constexpr float VT13_ANALOG_CENTER = 1024.0f;
    constexpr float VT13_ANALOG_RANGE  = 660.0f;

    /*
     * 鼠标位移原始值是 int16_t。直接按 32768 归一化会导致实际移动量太小，
     * 乘 100 后经常变成 0，因此这里按可调灵敏度范围做键鼠模式转向映射。
     * raw = +/-1000 左右会对应 +/-1.00；如转向太灵/太慢，只改这里。
     */
    constexpr float VT13_MOUSE_X_RANGE = 320.0f;   /* S档：下板YAW/转向鼠标灵敏度。数值越小，鼠标越灵 */
    constexpr float VT13_MOUSE_Z_RANGE = 1000.0f;  /* 保留给瞬时映射/兼容 */
    constexpr float VT13_MOUSE_Z_DIAL_STEP_RANGE = 600.0f; /* 鼠标滚轮虚拟拨轮：raw/该值累加到[-1,1] */

    // static float Keymouse_Leg_Dial_Norm = 0.0f;

    static inline float BoardLink_Clamp_Norm(float value)
    {
        if (value > 1.0f) return 1.0f;
        if (value < -1.0f) return -1.0f;
        return value;
    }

    static inline float BoardLink_VT13_Raw_To_Norm(uint16_t raw_value)
    {
        return BoardLink_Clamp_Norm((static_cast<float>(raw_value) - VT13_ANALOG_CENTER) / VT13_ANALOG_RANGE);
    }

    static inline int8_t BoardLink_Norm_To_I8_100(float norm_value)
    {
        norm_value = BoardLink_Clamp_Norm(norm_value);
        return static_cast<int8_t>(norm_value * 100.0f);
    }

    /* 0x310 控制量直接按有符号定点发送：-100~100，代表 -1.0~+1.0。 */

    static inline int8_t BoardLink_VT13_Raw_To_I8_100(uint16_t raw_value)
    {
        return BoardLink_Norm_To_I8_100(BoardLink_VT13_Raw_To_Norm(raw_value));
    }


    static inline bool BoardLink_Key_Down(Enum_VT13_Key_Status key)
    {
        return key == VT13_Key_Status_TRIG_FREE_PRESSED || key == VT13_Key_Status_PRESSED;
    }

    static inline int8_t BoardLink_Keyboard_Axis_To_I8_100(bool negative_key, bool positive_key)
    {
        if (positive_key && !negative_key)
        {
            return BoardLink_Norm_To_I8_100(1.0f);
        }
        if (negative_key && !positive_key)
        {
            return BoardLink_Norm_To_I8_100(-1.0f);
        }
        return BoardLink_Norm_To_I8_100(0.0f);
    }


    static inline int8_t BoardLink_Mouse_Raw_To_I8_100(int16_t raw_value, float range)
    {
        if (range <= 1.0f)
        {
            range = 1.0f;
        }
        return BoardLink_Norm_To_I8_100(static_cast<float>(raw_value) / range);
    }


    static inline uint16_t Clamp_U16(uint16_t value, uint16_t min_value, uint16_t max_value)
    {
        if (value < min_value) return min_value;
        if (value > max_value) return max_value;
        return value;
    }

    static inline int16_t BoardLink_Clamp_I16(float value)
    {
        if (value > 32767.0f) return 32767;
        if (value < -32768.0f) return -32768;
        return static_cast<int16_t>(value);
    }

    static inline uint8_t BoardLink_DR16_S1_To_Robot_Status(Enum_DR16_Switch_Status s1)
    {
        switch (s1)
        {
            case DR16_Switch_Status_UP:
                // [2026-09-13] UP已改为自转运行档；同步诊断解释，避免误报状态分叉。
                return VT13_Mode_Switch_N;
            case DR16_Switch_Status_MIDDLE:
                return VT13_Mode_Switch_N;  /* 1：S1中，普通遥控 */
            case DR16_Switch_Status_DOWN:
                /* [0x310模式语义一致性 2026-08-02]
                 * 修复：S1下是否代表键鼠必须服从全局配置，不能在BoardLink里固定解释为2。 */
#if USER_TASK_DR16_DOWN_AS_KEY_MODE
                return VT13_Mode_Switch_S;  /* 2：配置为键鼠/特殊模式 */
#else
                return VT13_Mode_Switch_N;  /* 1：当前配置仍按普通遥控模式 */
#endif
            default:
                return VT13_Mode_Switch_C;
        }
    }
}

void Class_Board_Link::Init(CAN_HandleTypeDef *hcan,
                            Class_Remote_VT13 *vt13,
                            Class_DR16 *dr16,
                            Class_Referee *referee,
                            Class_Board_IMU *board_imu,
                            Class_DM_IMU *external_big_yaw_imu,
                            Class_NUC_Navigation *nuc_navigation,
                            Class_Gimbal *gimbal)
{
    VT13 = vt13;
    DR16 = dr16;
    Referee = referee;
    Board_IMU = board_imu;
    /* [双YAW反馈链 2026-08-01]
     * 新增：保存外置大YAW IMU指针，供0x312构帧使用。 */
    External_Big_Yaw_IMU = external_big_yaw_imu;
    /* [NUC导航链路 2026-09-07]
     * 修改：板间0x314的数据源切换为USB CDC专用解析器，USART1视觉对象不再参与导航构帧。 */
    NUC_Navigation = nuc_navigation;
    Gimbal = gimbal;

    if (hcan == nullptr)
    {
        CAN_Manage_Object = nullptr;
    }
    else if (hcan->Instance == CAN1)
    {
        CAN_Manage_Object = &CAN1_Manage_Object;
    }
    else if (hcan->Instance == CAN2)
    {
        CAN_Manage_Object = &CAN2_Manage_Object;
    }
    else
    {
        CAN_Manage_Object = nullptr;
    }

    Referee_Link_Online = false;
    Last_Referee_Rx_Tick = 0U;
    // [16路PID观测 2026-11-02] 重新初始化不得沿用旧下板的完整组或半组观测。
    Chassis_Twist_Pending_Mask = 0U; // [底盘观测 2026-12-26] 重初始化丢弃半组。
    Big_Yaw_PID_Pending_Mask = 0U;
    BoardLink_Debug_Info.Big_Yaw_PID_Valid = false;
    BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count = 0U;
    BoardLink_Debug_Info.Last_Rx_Big_Yaw_PID_Tick = 0U;
    Resolved_Robot_Status = VT13_Mode_Switch_C;
    // [2026-09-13] 初始化不继承上次自转请求；收到有效遥控且完成仲裁后才可运行。
    Resolved_Chassis_Mode = BoardLink_Chassis_Mode_MANUAL;
    BoardLink_Debug_Info = Struct_BoardLink_Debug_Info{};
}

void Class_Board_Link::Set_Resolved_Robot_Status(uint8_t robot_status, uint8_t chassis_mode)
{
    /* [0x310整机状态唯一真值源 2026-08-02]
     * 新增：Robot完成模式仲裁后在此发布唯一状态；越界值立即回落待机，禁止错误状态开放下板大YAW。 */
    Resolved_Robot_Status = (robot_status <= VT13_Mode_Switch_S) ?
        robot_status : VT13_Mode_Switch_C;
    /* [S1上档逆时针自转 2026-09-13]
     * 新增：非法底盘模式也按安全失能处理；状态0时清除旧模式，禁止失联后保留自转请求。 */
    if (chassis_mode > BoardLink_Chassis_Mode_CHASSIS_FOLLOW)
    {
        Resolved_Robot_Status = VT13_Mode_Switch_C;
    }
    Resolved_Chassis_Mode = (Resolved_Robot_Status != VT13_Mode_Switch_C) ?
        chassis_mode : static_cast<uint8_t>(BoardLink_Chassis_Mode_MANUAL);
    BoardLink_Debug_Info.Resolved_Robot_Status = Resolved_Robot_Status;
}

void Class_Board_Link::Build_TX_Frame(Struct_BoardLink_Master_To_Slave_Control *frame) const
{
    if (frame == nullptr)
    {
        return;
    }

    std::memset(frame, 0, sizeof(*frame));

    /*
     * 0x310 当前转发整机仲裁状态和DR16平移量：
     * byte0  robot_status = Robot最终仲裁结果0/1/2
     * byte1  left_x       = DR16 CH2（本工程解析为 Left_X）
     * byte2  left_y       = DR16 CH3（本工程解析为 Left_Y）
     * byte3  chassis_mode = 0手动/1逆时针自转/2导航/3底盘跟随
     * byte4~5 small_yaw_relative_angle_cdeg = 小YAW相对大YAW机械角，0.01deg
     * byte6~7 small_yaw_relative_rate_mradps = 同源相对角速度，0.001rad/s
     */
    /* [0x310整机状态唯一真值源 2026-08-02]
     * 修复：byte0只发送Class_Robot最终仲裁结果，不再由BoardLink二次读取DR16决定待机。 */
    frame->robot_status = Resolved_Robot_Status;
    frame->left_x = BoardLink_Norm_To_I8_100(0.0f);
    frame->left_y = BoardLink_Norm_To_I8_100(0.0f);
    /* [S1上档逆时针自转 2026-09-13]
     * 修改：byte3只传仲裁后的模式，不读取右摇杆或滚轮；异常/启动时默认无自转。 */
    frame->chassis_mode = BoardLink_Chassis_Mode_MANUAL;

    // 机械反馈只参与坐标转换，不关联IMU就绪或额外的整车使能条件。
    // isfinite仅避免非数浮点转整数；异常字段留零，不改变robot_status或底盘模式。
    if (Gimbal != nullptr)
    {
        const float angle_deg = Gimbal->Get_Small_Yaw_Rel_Deg();
        const float rate_rad_s = Gimbal->Yaw_Motor.Get_Now_Omega();
        if (std::isfinite(angle_deg))
        {
            frame->small_yaw_relative_angle_cdeg = BoardLink_Clamp_I16(angle_deg * 100.0f);
        }
        if (std::isfinite(rate_rad_s))
        {
            frame->small_yaw_relative_rate_mradps = BoardLink_Clamp_I16(rate_rad_s * 1000.0f);
        }
    }

    /* [0x310状态分叉诊断 2026-08-02]
     * 新增：DR16原始档位仅保留为诊断量；遥控器离线时平移保持零且不伪造状态不一致。 */
    BoardLink_Debug_Info.Raw_DR16_Robot_Status = VT13_Mode_Switch_C;
    BoardLink_Debug_Info.Raw_DR16_Robot_Status_Valid = false;
    BoardLink_Debug_Info.Robot_Status_Mismatch = false;
    if (DR16 == nullptr || DR16->Get_Status() != DR16_Status_ENABLE)
    {
        // [2026-09-13] 遥控失联即发安全状态0，不等待下个10ms仲裁才撤销自转。
        frame->robot_status = VT13_Mode_Switch_C;
        return;
    }

    BoardLink_Debug_Info.Raw_DR16_Robot_Status =
        BoardLink_DR16_S1_To_Robot_Status(DR16->Get_Left_Switch());
    BoardLink_Debug_Info.Raw_DR16_Robot_Status_Valid = true;
    BoardLink_Debug_Info.Robot_Status_Mismatch =
        BoardLink_Debug_Info.Raw_DR16_Robot_Status != Resolved_Robot_Status;
    if (BoardLink_Debug_Info.Robot_Status_Mismatch)
    {
        ++BoardLink_Debug_Info.Robot_Status_Mismatch_Count;
    }

    /* [S1上档逆时针自转 2026-09-13]
     * 修改：安全状态下平移和模式保持零；正常状态发送CH2/CH3平移及同一周期仲裁的模式。 */
    if (frame->robot_status == VT13_Mode_Switch_C) return;
    frame->left_x = BoardLink_Norm_To_I8_100(DR16->Get_Left_X());
    frame->left_y = BoardLink_Norm_To_I8_100(DR16->Get_Left_Y());
    frame->chassis_mode = Resolved_Chassis_Mode;
}

void Class_Board_Link::Build_Gimbal_IMU_Frame(Struct_BoardLink_Master_To_Slave_Gimbal_IMU *frame) const
{
    if (frame == nullptr)
    {
        return;
    }

    std::memset(frame, 0, sizeof(*frame));

#if USER_TASK_ENABLE_EXTERNAL_BIG_YAW_IMU
    if (External_Big_Yaw_IMU == nullptr)
    {
        return;
    }

    const uint32_t now_tick = HAL_GetTick();
    /* [External IMU timeout consistency 2026-08-02]
     * Reuse the allocator timeout so 0x312 status and local readiness cannot
     * silently disagree after a later parameter adjustment. */
    const bool alive = External_Big_Yaw_IMU->Is_Alive(
        USER_TASK_DUAL_YAW_BIG_IMU_TIMEOUT_MS, now_tick);
    const double startup_zero_yaw_deg = External_Big_Yaw_IMU->Get_Yaw_From_Startup_Zero_Deg();
    const float raw_yaw_rate_dps = External_Big_Yaw_IMU->Get_Yaw_Rate_Dps();
    const bool startup_zero_valid = External_Big_Yaw_IMU->Is_Yaw_Startup_Zero_Valid();
    const uint8_t coordinate_epoch = External_Big_Yaw_IMU->Get_Yaw_Coordinate_Epoch();
    const bool angle_valid = alive && startup_zero_valid &&
                             (coordinate_epoch != 0U) && std::isfinite(startup_zero_yaw_deg);
    const bool rate_valid = angle_valid &&
                            External_Big_Yaw_IMU->Is_Yaw_Rate_Ready() &&
                            std::isfinite(raw_yaw_rate_dps);

    /* [大YAW启动世界零点 2026-08-02]
     * 修改：0x312发送“本次上板启动方向=0deg”的连续世界角，不再发送IMU任意原始上电值；
     * 这只改变软件坐标，不会写电机零点或IMU参数。 */
    /* [Dual-yaw coordinate sign 2026-08-02]
     * Added one shared world-direction sign to both continuous angle and rate.
     * Its current +1 value preserves prior frames; a later direction correction
     * will keep 0x312 and the allocator in the same coordinate domain. */
    /* [External IMU finite-value guard 2026-08-02]
     * Fixed unsafe NaN/Inf-to-integer conversion in 0x312. Invalid values are
     * encoded as zero with their status bits cleared, so the lower board can
     * never mistake a recently received but numerically bad frame for feedback. */
    if (angle_valid)
    {
        double yaw_total_mdeg = USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN *
                                 startup_zero_yaw_deg * 1000.0;
        if (yaw_total_mdeg > 2147483647.0) yaw_total_mdeg = 2147483647.0;
        if (yaw_total_mdeg < -2147483648.0) yaw_total_mdeg = -2147483648.0;
        frame->yaw_total_mdeg = static_cast<int32_t>(yaw_total_mdeg);
    }
    if (rate_valid)
    {
        frame->yaw_rate_dps10 = BoardLink_Clamp_I16(
            USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN * raw_yaw_rate_dps * 10.0f);
    }

    frame->status = static_cast<uint8_t>((coordinate_epoch & 0x0FU) << 4U);
    if (angle_valid)
    {
        frame->status |= 0x01U;
        frame->status |= 0x02U;
        frame->status |= 0x08U;
    }
    if (rate_valid)
    {
        frame->status |= 0x04U;
    }
#endif

    /* [双YAW反馈链 2026-08-01]
     * 新增：即使IMU离线也递增板间序号，使下板能区分“板间在线但IMU失效”和“板间掉线”。 */
    static uint8_t imu_seq = 0U;
    frame->seq = ++imu_seq;
}

void Class_Board_Link::Build_Nav_Frame(Struct_BoardLink_Master_To_Slave_Nav *frame)
{
    if (frame == nullptr)
    {
        return;
    }

    std::memset(frame, 0, sizeof(*frame));

    // 即使 NUC 离线也保留 DOWN 请求，由下板进入 NAV_WAIT，禁止回退旧摇杆目标。
    bool control_request = Resolved_Robot_Status != VT13_Mode_Switch_C;
#if USER_TASK_NUC_NAVIGATION_REQUIRE_DR16_DOWN
    /* [S1上档逆时针自转 2026-09-13]
     * 修改：0x314的导航请求服从Robot已仲裁模式，与0x310保持一致；仍要求DR16在线。 */
    control_request = control_request && DR16 != nullptr &&
        DR16->Get_Status() == DR16_Status_ENABLE &&
        Resolved_Chassis_Mode == BoardLink_Chassis_Mode_NAVIGATION;
#endif

    Struct_NUC_Navigation_Snapshot snapshot{};
    const bool source_online = NUC_Navigation != nullptr &&
        NUC_Navigation->Read_Snapshot(&snapshot, USER_TASK_NUC_NAVIGATION_TIMEOUT_MS);

    frame->status = BoardLink_Nav_Status_BIG_YAW_FRAME;
    if (source_online)
    {
        frame->status |= BoardLink_Nav_Status_SOURCE_ONLINE;
        // NUC: +vx = big-YAW forward, +vy = big-YAW left. Do not swap axes.
        // Keep the existing RC/chassis signs: forward matches RC +left_y,
        // left matches RC -left_x. RC currently uses f=-left_y, l=+left_x.
        // Assumption to verify on hardware: pushing forward gives left_y > 0.
        constexpr float nav_forward_to_control_sign = -1.0f;
        constexpr float nav_left_to_control_sign = -1.0f;
        frame->vx_mmps = BoardLink_Clamp_I16(nav_forward_to_control_sign * snapshot.vx_mps * 1000.0f);
        frame->vy_mmps = BoardLink_Clamp_I16(nav_left_to_control_sign * snapshot.vy_mps * 1000.0f);
        // 0x314 的第三轴只表示底盘自转。V2 的 vz 属于大 YAW，绝不透传到这里。
        frame->vz_mradps = 0;
    }
    if (control_request)
    {
        frame->status |= BoardLink_Nav_Status_CONTROL_REQUEST;
    }

    static uint8_t nav_seq = 0U;
    frame->seq = ++nav_seq;
    BoardLink_Debug_Info.NUC_Source_Online = source_online;
    BoardLink_Debug_Info.NUC_Control_Request = control_request;
    BoardLink_Debug_Info.NUC_Data_Age_Ms = (NUC_Navigation != nullptr) ?
        NUC_Navigation->Data_Age_Ms : 0xFFFFFFFFU;
}

void Class_Board_Link::Send_Control_Frame(const Struct_BoardLink_Master_To_Slave_Control &frame)
{
#if !USER_TASK_ENABLE_BOARD_LINK_TX
    (void)frame;
    return;
#endif

    if (CAN_Manage_Object == nullptr || CAN_Manage_Object->CAN_Handler == nullptr)
    {
        return;
    }

    Struct_BoardLink_Master_To_Slave_Control tx_frame = frame;
    BoardLink_Debug_Info.Tx_Control = frame;
    CAN_Send_Data(CAN_Manage_Object->CAN_Handler,
                  BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_CONTROL,
                  reinterpret_cast<uint8_t *>(&tx_frame),
                  sizeof(tx_frame));
    BoardLink_Debug_Info.Tx_Control_Count++;
    BoardLink_Debug_Info.Last_Tx_Control_Tick = HAL_GetTick();
}

void Class_Board_Link::Send_Gimbal_IMU_Frame(const Struct_BoardLink_Master_To_Slave_Gimbal_IMU &frame)
{
#if !USER_TASK_ENABLE_BOARD_LINK_TX
    (void)frame;
    return;
#endif

    if (CAN_Manage_Object == nullptr || CAN_Manage_Object->CAN_Handler == nullptr)
    {
        return;
    }

    Struct_BoardLink_Master_To_Slave_Gimbal_IMU tx_frame = frame;
    BoardLink_Debug_Info.Tx_Gimbal_IMU = frame;
    BoardLink_Debug_Info.Tx_Gimbal_IMU_Count++;
    BoardLink_Debug_Info.Last_Tx_Gimbal_IMU_Tick = HAL_GetTick();

    CAN_Send_Data(CAN_Manage_Object->CAN_Handler,
                  BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_GIMBAL_IMU,
                  reinterpret_cast<uint8_t *>(&tx_frame),
                  sizeof(tx_frame));
}

void Class_Board_Link::TIM_5ms_Send_Gimbal_IMU_PeriodElapsedCallback()
{
    /* [双YAW反馈链 2026-08-01]
     * 修改：0x312以5ms固定周期发送，当前批次只传反馈，不携带任何大YAW使能或目标。 */
    Struct_BoardLink_Master_To_Slave_Gimbal_IMU imu_frame{};
    Build_Gimbal_IMU_Frame(&imu_frame);
    Send_Gimbal_IMU_Frame(imu_frame);
}

void Class_Board_Link::TIM_10ms_Send_Accel()
{
#if USER_TASK_ENABLE_BOARD_LINK_TX && USER_TASK_ENABLE_DM_IMU
    if (External_Big_Yaw_IMU == nullptr || CAN_Manage_Object == nullptr ||
        CAN_Manage_Object->CAN_Handler == nullptr) return;
    uint8_t packet[8];
    uint32_t sequence = 0U;
    if (!External_Big_Yaw_IMU->Copy_Accel_Frame(packet, sequence) ||
        sequence == Last_Accel_Sequence_Sent) return;
    // Only forward new measurements; a lost IMU must not appear fresh downstairs.
    if (CAN_Send_Data(CAN_Manage_Object->CAN_Handler,
            BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_ACCEL, packet, sizeof(packet)) == HAL_OK)
        Last_Accel_Sequence_Sent = sequence;
#endif
}

void Class_Board_Link::Send_Big_Yaw_Command_Frame(const Struct_BoardLink_Master_To_Slave_Big_Yaw_Command &frame)
{
#if !USER_TASK_ENABLE_BOARD_LINK_TX
    (void)frame;
    return;
#endif

    if (CAN_Manage_Object == nullptr || CAN_Manage_Object->CAN_Handler == nullptr)
    {
        return;
    }

    /* [双YAW板间协议 2026-08-01]
     * 修改：0x313记录为统一BigYawCommand，不再使用“AutoAim专用目标”的旧调试语义。 */
    Struct_BoardLink_Master_To_Slave_Big_Yaw_Command tx_frame = frame;
    BoardLink_Debug_Info.Tx_Big_Yaw_Command = frame;
    BoardLink_Debug_Info.Tx_Big_Yaw_Command_Count++;
    BoardLink_Debug_Info.Last_Tx_Big_Yaw_Command_Tick = HAL_GetTick();

    CAN_Send_Data(CAN_Manage_Object->CAN_Handler,
                  BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_BIG_YAW_COMMAND,
                  reinterpret_cast<uint8_t *>(&tx_frame),
                  sizeof(tx_frame));
}

void Class_Board_Link::Send_Big_Yaw_Command(float yaw_target_deg, float yaw_rate_dps, uint8_t mode)
{
    Struct_BoardLink_Master_To_Slave_Big_Yaw_Command frame{};

    /* [双YAW板间协议 2026-08-01]
     * 新增：命令定点化前做有限值和范围保护；非法mode强制降级为DISABLED。 */
    double target_mdeg = std::isfinite(yaw_target_deg) ? static_cast<double>(yaw_target_deg) * 1000.0 : 0.0;
    if (target_mdeg > 2147483647.0) target_mdeg = 2147483647.0;
    if (target_mdeg < -2147483648.0) target_mdeg = -2147483648.0;
    frame.yaw_target_mdeg = static_cast<int32_t>(target_mdeg);
    frame.yaw_rate_dps10 = std::isfinite(yaw_rate_dps) ? BoardLink_Clamp_I16(yaw_rate_dps * 10.0f) : 0;
    frame.mode = (mode <= BoardLink_Big_Yaw_Command_Mode_RELATIVE_HOLD)
                     ? mode
                     : BoardLink_Big_Yaw_Command_Mode_DISABLED;

    static uint8_t big_yaw_command_seq = 0U;
    frame.seq = ++big_yaw_command_seq;

    Send_Big_Yaw_Command_Frame(frame);
}

void Class_Board_Link::Send_Nav_Frame(const Struct_BoardLink_Master_To_Slave_Nav &frame)
{
#if !USER_TASK_ENABLE_BOARD_LINK_TX
    (void)frame;
    return;
#endif

    if (CAN_Manage_Object == nullptr || CAN_Manage_Object->CAN_Handler == nullptr)
    {
        return;
    }

    Struct_BoardLink_Master_To_Slave_Nav tx_frame = frame;
    BoardLink_Debug_Info.Tx_Nav = frame;
    BoardLink_Debug_Info.Tx_Nav_Count++;
    BoardLink_Debug_Info.Last_Tx_Nav_Tick = HAL_GetTick();

    /* [导航CAN提交结果 2026-10-09]
     * 修复：不再忽略HAL返回值，区分尝试提交与真正进入邮箱；失败不阻塞、不重发过期速度。
     * HAL_OK仅说明入邮箱成功，是否到达下板仍须看BoardLink_Nav_Rx_Count或总线抓包。 */
    const uint8_t tx_status = CAN_Send_Data(CAN_Manage_Object->CAN_Handler,
                                          BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_NAV,
                                          reinterpret_cast<uint8_t *>(&tx_frame),
                                          sizeof(tx_frame));
    BoardLink_Debug_Info.Tx_Nav_Last_Status = tx_status;
    if (tx_status == HAL_OK)
    {
        ++BoardLink_Debug_Info.Tx_Nav_Accepted_Count;
    }
    else
    {
        ++BoardLink_Debug_Info.Tx_Nav_Failed_Count;
    }
}

void Class_Board_Link::TIM_1ms_Send_Control_PeriodElapsedCallback()
{
    Struct_BoardLink_Master_To_Slave_Control control_frame{};
    Build_TX_Frame(&control_frame);
    Send_Control_Frame(control_frame);
}

void Class_Board_Link::TIM_10ms_Send_PeriodElapsedCallback()
{
    // 0x314 每 10 ms 发送导航平移和状态。离线继续发送零值并清除来源在线位。
    Struct_BoardLink_Master_To_Slave_Nav nav_frame{};
    Build_Nav_Frame(&nav_frame);
    Send_Nav_Frame(nav_frame);

    if (Last_Referee_Rx_Tick == 0U || (HAL_GetTick() - Last_Referee_Rx_Tick) > 300U)
    {
        Referee_Link_Online = false;
    }

    /* [双YAW板间协议 2026-08-01]
     * 新增：上板独立计算0x315帧龄；状态回传超过50ms立即标记离线，后续分配器不能沿用旧状态。 */
    if (BoardLink_Debug_Info.Last_Rx_Big_Yaw_State_Tick == 0U)
    {
        BoardLink_Debug_Info.Rx_Big_Yaw_State_Age_Ms = 0xFFFFFFFFU;
        BoardLink_Debug_Info.Big_Yaw_State_Online = false;
    }
    else
    {
        BoardLink_Debug_Info.Rx_Big_Yaw_State_Age_Ms =
            HAL_GetTick() - BoardLink_Debug_Info.Last_Rx_Big_Yaw_State_Tick;
        BoardLink_Debug_Info.Big_Yaw_State_Online =
            BoardLink_Debug_Info.Rx_Big_Yaw_State_Age_Ms <= 50U;
    }
}

void Class_Board_Link::Update_Referee_From_Base_Frame(const uint8_t *data)
{
    if (Referee == nullptr || data == nullptr)
    {
        return;
    }

    Struct_BoardLink_Slave_To_Master_Referee_Base frame{};
    std::memcpy(&frame, data, sizeof(frame));

    BoardLink_Debug_Info.Rx_Referee_Base = frame;
    BoardLink_Debug_Info.Rx_Referee_Base_Count++;
    BoardLink_Debug_Info.Last_Rx_Referee_Base_Tick = HAL_GetTick();

    /* [双YAW板间协议 2026-08-01]
     * 修复：按下板真实6字节0x311更新比赛阶段、剩余时间、血量和中部增益，禁止再越界读取8字节热量结构。 */
    Referee->Game_Status.Game_Progress = static_cast<uint8_t>(frame.stage_enum & 0x0FU);
    Referee->Game_Status.Stage_Remain_Time = frame.stage_remain_time;
    Referee->Robot_Status.Current_HP = frame.current_hp;
    constexpr uint32_t middle_buff_mask = (1UL << 21U);
    if (frame.middle_buff_status != 0U)
    {
        Referee->Event_Data.event_data |= middle_buff_mask;
    }
    else
    {
        Referee->Event_Data.event_data &= ~middle_buff_mask;
    }

    Referee_Link_Online = true;
    Last_Referee_Rx_Tick = HAL_GetTick();
}

void Class_Board_Link::Update_Big_Yaw_State_Frame(const uint8_t *data)
{
    if (data == nullptr)
    {
        return;
    }

    Struct_BoardLink_Slave_To_Master_Big_Yaw_State frame{};
    std::memcpy(&frame, data, sizeof(frame));

    /* [大YAW命令确认握手 2026-08-02]
     * 修改：0x315.seq解释为下板最近接受的0x313序号。允许最多落后3帧，兼容5ms命令与状态帧相位差；
     * 若ACK持续落后，上板保持大YAW目标反积分，不能把未确认命令当成已执行。 */
    if (BoardLink_Debug_Info.Tx_Big_Yaw_Command_Count > 0U)
    {
        BoardLink_Debug_Info.Big_Yaw_Command_Ack_Lag = static_cast<uint8_t>(
            BoardLink_Debug_Info.Tx_Big_Yaw_Command.seq - frame.seq);
        BoardLink_Debug_Info.Big_Yaw_Command_Ack_Recent =
            ((frame.status & 0x02U) != 0U) &&
            (BoardLink_Debug_Info.Big_Yaw_Command_Ack_Lag <= USER_TASK_DUAL_YAW_COMMAND_ACK_MAX_LAG);
        if (((frame.status & 0x02U) != 0U) &&
            !BoardLink_Debug_Info.Big_Yaw_Command_Ack_Recent)
        {
            ++BoardLink_Debug_Info.Rx_Big_Yaw_State_Ack_Mismatch_Count;
        }
    }
    else
    {
        BoardLink_Debug_Info.Big_Yaw_Command_Ack_Lag = 0xFFU;
        BoardLink_Debug_Info.Big_Yaw_Command_Ack_Recent = false;
    }

    BoardLink_Debug_Info.Rx_Big_Yaw_State = frame;
    ++BoardLink_Debug_Info.Rx_Big_Yaw_State_Count;
    BoardLink_Debug_Info.Last_Rx_Big_Yaw_State_Tick = HAL_GetTick();
}

void Class_Board_Link::Update_Bullet_Speed_Frame(const uint8_t *data)
{
    if (data == nullptr)
    {
        return;
    }

    Struct_BoardLink_Slave_To_Master_Bullet_Speed frame{};
    std::memcpy(&frame, data, sizeof(frame));
    BoardLink_Debug_Info.Rx_Bullet_Speed = frame;
    ++BoardLink_Debug_Info.Rx_Bullet_Speed_Count;
    BoardLink_Debug_Info.Last_Rx_Bullet_Speed_Tick = HAL_GetTick();

    /* [双YAW板间协议 2026-08-01]
     * 新增：接收迁移后的0x316弹速；只在数值有限且处于物理合理范围时更新上板裁判缓存。 */
    if (Referee != nullptr && std::isfinite(frame.bullet_speed_mps) &&
        frame.bullet_speed_mps >= 0.0f && frame.bullet_speed_mps <= 100.0f)
    {
        Referee->Shoot_Data.initial_speed = frame.bullet_speed_mps;
    }
}

/* [16路PID观测 2026-11-02] 四片最多间隔20ms；缺片、异序号或无效数值均不发布，保持控制协议独立。 */
void Class_Board_Link::Update_Big_Yaw_PID_Frame(const uint8_t *data)
{
    Struct_BoardLink_Slave_To_Master_Big_Yaw_PID frame{};
    std::memcpy(&frame, data, sizeof(frame));
    const uint32_t now = HAL_GetTick();
    if (frame.index >= 4U || frame.valid != 1U || !std::isfinite(frame.value))
    {
        Big_Yaw_PID_Pending_Mask = 0U;
        BoardLink_Debug_Info.Big_Yaw_PID_Valid = false;
        return;
    }
    if (frame.index == 0U)
    {
        Big_Yaw_PID_Pending_Seq = frame.sample_seq;
        Big_Yaw_PID_Pending_Tick = now;
        Big_Yaw_PID_Pending_Mask = 0U;
    }
    else if (Big_Yaw_PID_Pending_Mask == 0U)
    {
        return;
    }
    if (frame.sample_seq != Big_Yaw_PID_Pending_Seq ||
        now - Big_Yaw_PID_Pending_Tick > 20U)
    {
        Big_Yaw_PID_Pending_Mask = 0U;
        return;
    }
    Big_Yaw_PID_Pending_Values[frame.index] = frame.value;
    Big_Yaw_PID_Pending_Mask |= static_cast<uint8_t>(1U << frame.index);
    if (Big_Yaw_PID_Pending_Mask == 0x0FU)
    {
        BoardLink_Debug_Info.Big_Yaw_PID_Target_Deg = Big_Yaw_PID_Pending_Values[0];
        BoardLink_Debug_Info.Big_Yaw_PID_Feedback_Deg = Big_Yaw_PID_Pending_Values[1];
        BoardLink_Debug_Info.Big_Yaw_PID_Target_Dps = Big_Yaw_PID_Pending_Values[2];
        BoardLink_Debug_Info.Big_Yaw_PID_Feedback_Dps = Big_Yaw_PID_Pending_Values[3];
        BoardLink_Debug_Info.Last_Rx_Big_Yaw_PID_Tick = now;
        BoardLink_Debug_Info.Big_Yaw_PID_Valid = true;
        ++BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count;
        Big_Yaw_PID_Pending_Mask = 0U;
    }
}

// [底盘观测 2026-12-26] 六片同序号且20ms内到齐才发布；无效/过期数据不用于控制。
void Class_Board_Link::Update_Chassis_Twist_Frame(const uint8_t *data)
{
    Struct_BoardLink_Slave_To_Master_Chassis_Twist frame{};
    std::memcpy(&frame, data, sizeof(frame));
    const uint32_t now = HAL_GetTick();
    if (frame.index >= 6U || frame.valid != 1U || !std::isfinite(frame.value))
    {
        Chassis_Twist_Pending_Mask = 0U;
        BoardLink_Debug_Info.Chassis_Twist_Valid = false;
        return;
    }
    if (frame.index == 0U)
    {
        Chassis_Twist_Pending_Seq = frame.sample_seq;
        Chassis_Twist_Pending_Tick = now;
        Chassis_Twist_Pending_Mask = 0U;
    }
    else if (Chassis_Twist_Pending_Mask == 0U)
    {
        return;
    }
    if (frame.sample_seq != Chassis_Twist_Pending_Seq ||
        now - Chassis_Twist_Pending_Tick > 20U)
    {
        Chassis_Twist_Pending_Mask = 0U;
        return;
    }
    Chassis_Twist_Pending_Values[frame.index] = frame.value;
    Chassis_Twist_Pending_Mask |= static_cast<uint8_t>(1U << frame.index);
    if (Chassis_Twist_Pending_Mask == 0x3FU)
    {
        for (uint8_t i = 0U; i < 6U; ++i)
            BoardLink_Debug_Info.Chassis_Twist_Values[i] = Chassis_Twist_Pending_Values[i];
        BoardLink_Debug_Info.Last_Rx_Chassis_Twist_Tick = now;
        BoardLink_Debug_Info.Chassis_Twist_Valid = true;
        ++BoardLink_Debug_Info.Rx_Chassis_Twist_Count;
        Chassis_Twist_Pending_Mask = 0U;
    }
}

void Class_Board_Link::CAN_RxCpltCallback(Struct_CAN_Rx_Buffer *can_rx_message)
{
    if (can_rx_message == nullptr)
    {
        return;
    }

    switch (can_rx_message->Header.StdId)
    {
        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_REFEREE_BASE:
            if (can_rx_message->Header.DLC == sizeof(Struct_BoardLink_Slave_To_Master_Referee_Base))
            {
                Update_Referee_From_Base_Frame(can_rx_message->Data);
            }
            break;

        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_STATE:
            if (can_rx_message->Header.DLC == sizeof(Struct_BoardLink_Slave_To_Master_Big_Yaw_State))
            {
                Update_Big_Yaw_State_Frame(can_rx_message->Data);
            }
            break;

        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BULLET_SPEED:
            if (can_rx_message->Header.DLC == sizeof(Struct_BoardLink_Slave_To_Master_Bullet_Speed))
            {
                Update_Bullet_Speed_Frame(can_rx_message->Data);
            }
            break;

        // [16路PID观测 2026-11-02] 新增只读观测入口，严格检查DLC，不复用0x315安全状态/命令ACK。
        // [底盘观测 2026-12-26] 不接受非8字节片段。
        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST:
            if (can_rx_message->Header.DLC == sizeof(Struct_BoardLink_Slave_To_Master_Chassis_Twist))
                Update_Chassis_Twist_Frame(can_rx_message->Data);
            break;

        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_PID:
            if (can_rx_message->Header.DLC == sizeof(Struct_BoardLink_Slave_To_Master_Big_Yaw_PID))
            {
                Update_Big_Yaw_PID_Frame(can_rx_message->Data);
            }
            break;

        default:
            break;
    }
}
