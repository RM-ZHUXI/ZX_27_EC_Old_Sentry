/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : ita_robot.cpp
  * @brief          : 机器人交互与模式仲裁实现。
  * @date           : 2026/4/8
  ******************************************************************************
  * @attention      : PC 姿态发送改为控制零点参考系下的云台位姿。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "ita_robot.h"
#include "task_config.h"

Class_Robot Robot;

// [手眼标定USB 2026-10-06] 仅支持BMI088/MEKF的2ms采样路径；实际500Hz到达率仍需NUC实测。
#if USER_TASK_ENABLE_VISION_CALIBRATION || USER_TASK_ENABLE_USB_AUTOAIM
static_assert(USER_TASK_ENABLE_BOARD_IMU && BOARD_IMU_ENABLE_KALMAN_MEKF &&
              BOARD_IMU_ENABLE_UPDATE_IN_CONTROL_TICK, "Calibration requires control-tick BMI088 MEKF");
static_assert(USER_TASK_VISION_CALIBRATION_SOURCE == USER_TASK_VISION_CALIBRATION_SOURCE_BOARD,
              "Only the rigidly mounted board IMU is supported for calibration");
static_assert(USER_TASK_VISION_CALIBRATION_PERIOD_MS == 2U && BOARD_IMU_LOOP_UPDATE_PERIOD_MS == 2U,
              "Calibration requires synchronized 2ms sample/send periods");
#endif
#if USER_TASK_ENABLE_USB_AUTOAIM
static_assert(USER_TASK_GIMBAL_PITCH_CTRL_MODE == USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU,
              "USB autoaim pitch mapping requires the calibrated board IMU control source");
static_assert(!BOARD_IMU_ENABLE_MOUNT_OFFSET, "USB autoaim must use calibration quaternion coordinates");
static_assert(USER_TASK_USB_AUTOAIM_YAW_SIGN == 1.0f || USER_TASK_USB_AUTOAIM_YAW_SIGN == -1.0f,
              "Yaw sign must be +/-1");
static_assert(USER_TASK_USB_AUTOAIM_PITCH_SIGN == 1.0f || USER_TASK_USB_AUTOAIM_PITCH_SIGN == -1.0f,
              "Pitch sign must be +/-1");
#endif

void Class_Robot::Init()
{
    // [手眼标定USB 2026-10-06] 先注册CDC诊断回调；IMU未ready时不会发送伪造姿态。
    Robot.Vision_Calibration.Init(USER_TASK_ENABLE_VISION_CALIBRATION != 0,
                                 USER_TASK_VISION_CALIBRATION_MAX_AGE_MS);
#if USER_TASK_ENABLE_VT13_REMOTE
    Robot.VT13.Init(&huart6);
#endif
#if USER_TASK_ENABLE_DR16_REMOTE
    Robot.DR16.Init(&huart3);
#endif
#if USER_TASK_ENABLE_USB_AIM_SP
    Robot.Vision_USB.Init();
#endif
#if USER_TASK_ENABLE_PC_COMMUNICATE
    Robot.PC_Communicate.Init(&huart1);
#endif
#if USER_TASK_ENABLE_NUC_NAVIGATION
    Robot.NUC_Communication.Init(Robot.NUC_Navigation);
#endif
#if USER_TASK_ENABLE_DM_IMU
    /* [双YAW改进 2026-07-31]
     * 修改：外置大YAW DM-IMU按独立总线配置初始化；当前实物为上板CAN1。
     * 删除当前配置下旧CAN2初始化路径，IMU的0x01请求会跟随此处保存的CAN句柄发送。 */
#if USER_TASK_EXTERNAL_BIG_YAW_IMU_CAN_BUS == 1
    Robot.DM_IMU.Init(&hcan1, DM_IMU_CANID);
#else
    Robot.DM_IMU.Init(&hcan2, DM_IMU_CANID);
#endif
#endif
    /* [双YAW反馈链 2026-08-01]
     * 修改：板间链路显式绑定外置大YAW DM IMU，供CAN2 0x312反馈帧使用。 */
    Robot.Board_Link.Init(&hcan2, &Robot.VT13, &Robot.DR16, &Robot.Referee,
                          &Robot.Board_IMU, &Robot.DM_IMU, &Robot.NUC_Navigation, &Robot.Gimbal);

#if USER_TASK_ENABLE_BOARD_IMU
    /*
     * 板载 IMU 只在这里完成基础初始化。
     * 把接收链稳定起来，再做姿态更新；
     * 这里不再做阻塞式上电校准，只保留基础 Init。
     */
    Robot.Board_IMU.Init(&hspi1);
#endif
#if USER_TASK_ENABLE_BOOSTER
    Robot.Booster.Init();
#endif
#if USER_TASK_ENABLE_GIMBAL
    /* [双YAW改进 2026-07-31]
     * 修改：上板小YAW 6020按实物接入CAN1；PITCH 4310继续保留在CAN2。
     * 修复：旧代码把两个云台轴都初始化到CAN2，导致CAN1上的0x205反馈和0x1FF控制槽位无法接通。 */
#if USER_TASK_SMALL_YAW_CAN_BUS == 1
    Robot.Gimbal.Init(&hcan1, &hcan2, &Robot.DM_IMU, &Robot.Board_IMU);
#else
    Robot.Gimbal.Init(&hcan2, &hcan2, &Robot.DM_IMU, &Robot.Board_IMU);
#endif
    Robot.Gimbal.Set_Yaw_Imu_Source(static_cast<Class_Gimbal::Enum_Imu_Source>(USER_TASK_GIMBAL_YAW_IMU_SOURCE_DEFAULT));
    Robot.Gimbal.Set_Pitch_Imu_Source(static_cast<Class_Gimbal::Enum_Imu_Source>(USER_TASK_GIMBAL_PITCH_IMU_SOURCE_DEFAULT));
    Robot.Gimbal.Set_Yaw_Imu_Feedback_Enable(USER_TASK_ENABLE_GIMBAL_YAW_IMU_FEEDBACK != 0);
    Robot.Gimbal.Set_Pitch_Imu_Feedback_Enable(USER_TASK_ENABLE_GIMBAL_PITCH_IMU_FEEDBACK != 0);
    Robot.Pitch_Motor_Enabled = false;
#endif
    /* [双YAW分配器37度限位路由同步 2026-08-03]
     * 修改：分配器直接复用小YAW控制器的正常目标范围（当前±73deg），确保目标夹紧、可达域和越界恢复共用同一边界。 */
    Robot.Dual_Yaw.Init(Gimbal_Tune::SMALL_YAW_TARGET_MIN_DEG,
                        Gimbal_Tune::SMALL_YAW_TARGET_MAX_DEG);
    Robot.Robot_Control_Flag = RC_CONTROL_MODE;
    Robot.Fire_Insurance = false;
    Robot.Shoot_Flag = SHOOT_OFF;
    Robot.AutoAim_Flag = false;
    Robot.AutoAim_User_Enable = false;
    Robot.AutoAim_Pause_Last_Pressed = false;
    Robot.Keymouse_Friction_Last_Pressed = false;
    Robot.NUC_AutoFire_User_Enable = (USER_TASK_NUC_AUTO_FIRE_MANUAL_ENABLE != 0);
    Robot.Standby_Mode = true;
    Robot.Cached_AutoAim_Valid = false;
    Robot.Cached_AutoAim_Yaw = 0.0f;
    Robot.Cached_AutoAim_Upper_Yaw = 0.0f;
    Robot.Cached_AutoAim_Lower_Yaw = 0.0f;
    Robot.Cached_AutoAim_Yaw_Vel = 0.0f;
    Robot.Cached_AutoAim_Fire = 0U; Robot.Algorithm_Fire_Allowed = false;
    Robot.Cached_AutoAim_Fire_Flag = SHOOT_OFF;
    Robot.Cached_AutoAim_Last_Tick = 0;
    Robot.PC_Bullet_Count = 0U;
    Robot.PC_Last_Shoot_Active = false;
}

void Class_Robot::Loop()
{
#if USER_TASK_ENABLE_BOARD_IMU && !BOARD_IMU_ENABLE_UPDATE_IN_CONTROL_TICK
    /* 可选兼容模式：如果不希望 IMU 进入控制节拍，就仍然在主循环按周期更新。 */
    static uint32_t tick_board_imu = 0U;
    const uint32_t now = HAL_GetTick();

    if (Robot.Board_IMU.Is_Init_OK() &&
        (tick_board_imu == 0U || (now - tick_board_imu) >= BOARD_IMU_LOOP_UPDATE_PERIOD_MS))
    {
        tick_board_imu = now;
        Robot.Board_IMU.Update();
    }
#endif
}

void Class_Robot::TIM_100ms_Alive_PeriodElapsedCallback()
{
#if USER_TASK_ENABLE_PC_COMMUNICATE
    Robot.PC_Communicate.Output_RefreeData(Robot.Referee.Game_Status.Game_Progress,
                                          Robot.Referee.Game_Status.Stage_Remain_Time,
                                          Robot.Referee.Robot_Status.Current_HP,
                                          static_cast<uint8_t>((Robot.Referee.Event_Data.event_data >> 21U) & 0x01U));
#endif
#if USER_TASK_ENABLE_VT13_REMOTE
    Robot.VT13.TIM_100ms_Alive_PeriodElapsedCallback();
#endif
#if USER_TASK_ENABLE_DR16_REMOTE
    Robot.DR16.Check_Alive();
#endif
#if USER_TASK_ENABLE_BOOSTER
    Robot.Booster.Motor_Friction_Left.TIM_100ms_Alive_PeriodElapsedCallback();
    Robot.Booster.Motor_Friction_Right.TIM_100ms_Alive_PeriodElapsedCallback();
    Robot.Booster.Motor_Feeder.TIM_100ms_Alive_PeriodElapsedCallback();
#endif
#if USER_TASK_ENABLE_GIMBAL && USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL
    Robot.Gimbal.Yaw_Motor.TIM_100ms_Alive_PeriodElapsedCallback();
#endif
}

void Class_Robot::TIM_1000ms_Alive_PeriodElapsedCallback()
{
}

void Class_Robot::Refresh_AutoAim_Cache()
{
#if USER_TASK_ENABLE_USB_AUTOAIM
    using namespace VisionUsbProtocol;
    uint32_t rx_tick = 0U;
    const uint32_t now = HAL_GetTick();
    const Struct_Board_IMU_Attitude_Snapshot attitude = Board_IMU.Read_Attitude_Snapshot();
    float normalized[4], imu_yaw_rad, imu_pitch_rad;
#if USER_TASK_ENABLE_USB_FUSION
    Struct_NUC_Aim_Command cmd;
    const bool online = NUC_Communication.Read_Aim(cmd, now, USER_TASK_USB_AUTOAIM_TIMEOUT_MS, rx_tick);
    const bool control_requested = cmd.Requests_Control();
    const bool fire_requested = cmd.Requests_Fire();
#else
    // 保持旧 SP 的既有行为：只有 fire_mode=1 才接管。
    Command cmd;
    const bool online = Vision_USB.Read_Command(cmd, now, USER_TASK_USB_AUTOAIM_TIMEOUT_MS, rx_tick);
    const bool control_requested = cmd.fire_mode == 1U;
    const bool fire_requested = VisionUsbProtocol::RequestsFire(cmd.fire_mode);
#endif
    Cached_AutoAim_Valid = online && control_requested && attitude.valid &&
        now - attitude.update_tick <= USER_TASK_USB_AUTOAIM_MAX_IMU_AGE_MS &&
        Quaternion(attitude.q, normalized, imu_yaw_rad, imu_pitch_rad);
    Cached_AutoAim_Fire = Cached_AutoAim_Valid && fire_requested ? 1U : 0U;
    Cached_AutoAim_Fire_Flag = Cached_AutoAim_Fire ? SHOOT_ON : SHOOT_OFF;
    Cached_AutoAim_Yaw_Vel = 0.0f; // 对方跟随程序速度/加速度当前全0，本次不用前馈。
    if (Cached_AutoAim_Valid)
    {
        const float imu_yaw_target_deg = USER_TASK_USB_AUTOAIM_YAW_SIGN * cmd.yaw * RadToDeg +
                                         USER_TASK_USB_AUTOAIM_YAW_OFFSET_DEG;
        const float yaw_error = WrapDeg(imu_yaw_target_deg - imu_yaw_rad * RadToDeg);
        Cached_AutoAim_Upper_Yaw = Gimbal.Get_Small_Yaw_Rel_Deg() + yaw_error;
        // 从板载IMU参考系换入双YAW启动世界系：用当前实测枪口角加同一方向误差。
        // 每2ms重算，不将固定参考系偏置误当成一次增量命令持续累加。
        const double gun_now = USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN *
            DM_IMU.Get_Yaw_From_Startup_Zero_Deg() + Gimbal.Get_Small_Yaw_Rel_Deg();
        Cached_AutoAim_Lower_Yaw = static_cast<float>(gun_now + yaw_error);
        Cached_AutoAim_Yaw = Cached_AutoAim_Lower_Yaw;
        const float imu_pitch_target_deg = USER_TASK_USB_AUTOAIM_PITCH_SIGN * cmd.pitch * RadToDeg +
                                           USER_TASK_USB_AUTOAIM_PITCH_OFFSET_DEG;
        Struct_Board_IMU_Pitch_Map_Config pitch_map;
        pitch_map.map_enable = USER_TASK_PITCH_BOARD_IMU_MAP_ENABLE != 0;
        pitch_map.raw_min_deg = USER_TASK_PITCH_BOARD_IMU_RAW_MIN_DEG;
        pitch_map.raw_zero_deg = USER_TASK_PITCH_BOARD_IMU_RAW_ZERO_DEG;
        pitch_map.raw_max_deg = USER_TASK_PITCH_BOARD_IMU_RAW_MAX_DEG;
        pitch_map.feedback_min_deg = Gimbal_Tune::PITCH_FEEDBACK_MIN_DEG;
        pitch_map.feedback_zero_deg = Gimbal_Tune::PITCH_CONTROL_ZERO_DEG;
        pitch_map.feedback_max_deg = Gimbal_Tune::PITCH_FEEDBACK_MAX_DEG;
        pitch_map.fallback_zero_deg = 0.0f;
        pitch_map.sanity_min_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MIN_DEG;
        pitch_map.sanity_max_deg = Gimbal_Tune::PITCH_FEEDBACK_CLAMP_MAX_DEG;
        Cached_AutoAim_Pitch = Board_IMU.Map_Pitch_To_Feedback(pitch_map, imu_pitch_target_deg);
        Cached_AutoAim_Last_Tick = rx_tick;
    }
    // 2ms内响应超时，不能等待10ms状态任务才撤销上次的AutoAim_Flag。
    AutoAim_Flag = AutoAim_User_Enable && Cached_AutoAim_Valid && !Standby_Mode;
#elif USER_TASK_ENABLE_PC_COMMUNICATE
    if (PC_Communicate.VISION_Rx_Flag)
    {
        const uint8_t vision_mode = PC_Communicate.Get_Vision_Mode();
        const float vision_yaw = PC_Communicate.Get_Vision_Yaw();
        const float vision_pitch = PC_Communicate.Get_Vision_Pitch();

        const float upper_yaw_now_deg = Gimbal.Get_Output_Yaw_For_PC();
        const float lower_yaw_total_deg = Board_IMU.Is_Kalman_Ready() ?
                                          Board_IMU.Get_Yaw_Total() :
                                          upper_yaw_now_deg;
        const float now_pitch_deg = Gimbal.Get_Output_Pitch_For_PC();

        if (vision_mode == 0U)
        {
            Cached_AutoAim_Valid = false;
            Cached_AutoAim_Fire = 0U;
            Cached_AutoAim_Fire_Flag = SHOOT_OFF;
            Cached_AutoAim_Yaw_Vel = 0.0f;
        }
        else
        {
#if USER_TASK_PC_VISION_YAW_PITCH_MODE == USER_TASK_PC_VISION_TARGET_MODE_ABSOLUTE_DEG
            /* 上位机给绝对目标角：上板有限位 YAW 直接用目标角；
             * 下板 360°YAW 用当前连续角 + 最近方向误差，避免 -180/180 跳变。
             */
            float yaw_error = vision_yaw - upper_yaw_now_deg;
            while (yaw_error > 180.0f) yaw_error -= 360.0f;
            while (yaw_error < -180.0f) yaw_error += 360.0f;
            Cached_AutoAim_Upper_Yaw = vision_yaw;
            Cached_AutoAim_Lower_Yaw = lower_yaw_total_deg + yaw_error;
            Cached_AutoAim_Pitch = vision_pitch;
#else
            /* 默认：上位机给 yaw/pitch 偏差角，单位 deg。
             * 约定：YAW 加上对方给的偏差；PITCH 减去对方给的偏差。
             */
            Cached_AutoAim_Upper_Yaw = upper_yaw_now_deg + vision_yaw;
            Cached_AutoAim_Lower_Yaw = lower_yaw_total_deg + vision_yaw;
            Cached_AutoAim_Pitch = now_pitch_deg - vision_pitch;
#endif
            Cached_AutoAim_Yaw = Cached_AutoAim_Lower_Yaw;
            Cached_AutoAim_Yaw_Vel = 0.0f;
            Cached_AutoAim_Fire = 0U;
            Cached_AutoAim_Fire_Flag = SHOOT_OFF;
            Cached_AutoAim_Last_Tick = HAL_GetTick();
            Cached_AutoAim_Valid = true;
        }

        PC_Communicate.VISION_Rx_Flag = false;
    }

    if (Cached_AutoAim_Valid)
    {
        const uint32_t now = HAL_GetTick();
        if ((now - Cached_AutoAim_Last_Tick) > 80U)
        {
            Cached_AutoAim_Valid = false;
            Cached_AutoAim_Fire = 0U;
            Cached_AutoAim_Fire_Flag = SHOOT_OFF;
            Cached_AutoAim_Yaw_Vel = 0.0f;
        }
    }
#else
    Cached_AutoAim_Valid = false;
    Cached_AutoAim_Fire = 0U;
    Cached_AutoAim_Fire_Flag = SHOOT_OFF;
    Cached_AutoAim_Yaw_Vel = 0.0f;
#endif
}

void Class_Robot::Status_Control()
{
    bool has_valid_remote = false;
    Algorithm_Fire_Allowed = false;   // 每次仲裁先关，只有S2下档置true
    /* [S1上档逆时针自转 2026-09-13]
     * 新增：每次仲裁先清除旧自转/导航请求，防止遥控失联或切换控制源后残留自转。 */
    Chassis_Control_Mode = BoardLink_Chassis_Mode_MANUAL;

#if USER_TASK_ENABLE_VT13_REMOTE
    if (VT13.Get_Status() == VT13_Status_ENABLE)
    {
        has_valid_remote = true;

        const auto vt13_mode = VT13.Get_Mode_Switch_Raw();

        // ==================== 1. 先只由档位决定整机状态 ====================
        // C = 待机
        // N = 遥控器
        // S = 键鼠
        switch (vt13_mode)
        {
            case VT13_Mode_Switch_C:
            {
                Robot_Control_Flag = RC_CONTROL_MODE;
                Standby_Mode = true;

                Fire_Insurance = false;
                Shoot_Flag = SHOOT_OFF;

                AutoAim_User_Enable = false;
                AutoAim_Flag = false;
                AutoAim_Pause_Last_Pressed = false;
                Keymouse_Friction_Last_Pressed = false;
                return;
            }

            case VT13_Mode_Switch_N:
            {
                Robot_Control_Flag = RC_CONTROL_MODE;
                Standby_Mode = false;
                break;
            }

            case VT13_Mode_Switch_S:
            {
                Robot_Control_Flag = KEY_CONTROL_MODE;
                Standby_Mode = false;
                break;
            }

            default:
            {
                // 未知档位，安全待机
                Robot_Control_Flag = RC_CONTROL_MODE;
                Standby_Mode = true;

                Fire_Insurance = false;
                Shoot_Flag = SHOOT_OFF;

                AutoAim_User_Enable = false;
                AutoAim_Flag = false;
                AutoAim_Pause_Last_Pressed = false;
                Keymouse_Friction_Last_Pressed = false;
                return;
            }
        }

        // ==================== 2. 非待机后，再处理按键 ====================
        const auto key_down = [](Enum_VT13_Key_Status key) -> bool
        {
            return key == VT13_Key_Status_TRIG_FREE_PRESSED ||
                   key == VT13_Key_Status_PRESSED;
        };

        const bool vt13_trigger_pressed = (VT13.Get_Trigger_Raw() == VT13_Button_Pressed);
        const bool pause_pressed = key_down(VT13.Get_Pause_Key());

        const bool mouse_right_pressed = key_down(VT13.Get_Mouse_Right_Key());
        const bool mouse_left_pressed = key_down(VT13.Get_Mouse_Left_Key());

        const bool friction_key_pressed = key_down(VT13.Get_Keyboard_Key_Q());
        const bool feeder_reverse_key_pressed = key_down(VT13.Get_Keyboard_Key_R());

        if (Robot_Control_Flag == RC_CONTROL_MODE)
        {
            // N档：遥控器模式
            // 自瞄常开，暂停键状态仅作兼容记录
            AutoAim_User_Enable = true; // 识别/接管常开，暂停键不再关闭自瞄。
            AutoAim_Pause_Last_Pressed = pause_pressed;

            // 从S档切回N档时，避免Q键沿触发残留
            Keymouse_Friction_Last_Pressed = friction_key_pressed;

            // N档火控：扳机作为摩擦轮保险，拨轮控制拨弹
            Fire_Insurance = vt13_trigger_pressed;

#if USER_TASK_ENABLE_FEEDER_WITHOUT_FRICTION
            if (VT13.Get_Wheel() > 0.8f)
            {
                Shoot_Flag = SHOOT_ON;
            }
            else if (VT13.Get_Wheel() < -0.8f)
            {
                Shoot_Flag = DROP_OUT;
            }
            else
            {
                Shoot_Flag = SHOOT_OFF;
            }
#else
            if (Fire_Insurance && VT13.Get_Wheel() > 0.8f)
            {
                Shoot_Flag = SHOOT_ON;
            }
            else if (Fire_Insurance && VT13.Get_Wheel() < -0.8f)
            {
                Shoot_Flag = DROP_OUT;
            }
            else
            {
                Shoot_Flag = SHOOT_OFF;
            }
#endif
        }
        else
        {
            // S档：键鼠模式
            // 自瞄常开，鼠标右键状态仅作兼容记录
            AutoAim_User_Enable = true; // 识别/接管常开。
            AutoAim_Pause_Last_Pressed = mouse_right_pressed;

            // Q键单击切换摩擦轮
            if (friction_key_pressed && !Keymouse_Friction_Last_Pressed)
            {
                Fire_Insurance = !Fire_Insurance;
            }
            Keymouse_Friction_Last_Pressed = friction_key_pressed;

#if USER_TASK_ENABLE_FEEDER_WITHOUT_FRICTION
            if (feeder_reverse_key_pressed)
            {
                Shoot_Flag = DROP_OUT;
            }
            else if (mouse_left_pressed)
            {
                Shoot_Flag = SHOOT_ON;
            }
            else
            {
                Shoot_Flag = SHOOT_OFF;
            }
#else
            if (Fire_Insurance && feeder_reverse_key_pressed)
            {
                Shoot_Flag = DROP_OUT;
            }
            else if (Fire_Insurance && mouse_left_pressed)
            {
                Shoot_Flag = SHOOT_ON;
            }
            else
            {
                Shoot_Flag = SHOOT_OFF;
            }
#endif
        }

        // ==================== 3. 自瞄只决定是否使用PC数据，不能改Standby_Mode ====================
#if USER_TASK_ENABLE_GIMBAL_AUTOAIM
        AutoAim_Flag = AutoAim_User_Enable && Cached_AutoAim_Valid;
#else
        AutoAim_User_Enable = false;
        AutoAim_Flag = false;
#endif

        return;
    }
#endif

#if USER_TASK_ENABLE_DR16_REMOTE
    if (DR16.Get_Status() == DR16_Status_ENABLE)
    {
        has_valid_remote = true;

        switch (DR16.Get_Left_Switch())
        {
            case DR16_Switch_Status_UP:
                Robot_Control_Flag = RC_CONTROL_MODE;
                /* [S1上档逆时针自转 2026-09-13]
                 * 修改：UP开启正常云台运行并请求底盘逆时针自转；S2继续独立管理火控。
                 * 左摇杆可叠加平移，回中时纯自转；滚轮仍交给既有拨弹逻辑。 */
                Standby_Mode = false;
                Chassis_Control_Mode = BoardLink_Chassis_Mode_SPIN_CCW;
                AutoAim_Pause_Last_Pressed = false;
                Keymouse_Friction_Last_Pressed = false;
                break;

            case DR16_Switch_Status_MIDDLE:
                Robot_Control_Flag = RC_CONTROL_MODE;
                Standby_Mode = false;
#if USER_TASK_S1_MIDDLE_CHASSIS_FOLLOW
                Chassis_Control_Mode = BoardLink_Chassis_Mode_CHASSIS_FOLLOW;
#endif
                break;

            case DR16_Switch_Status_DOWN:
#if USER_TASK_DR16_DOWN_AS_KEY_MODE
                Robot_Control_Flag = KEY_CONTROL_MODE;
#else
                Robot_Control_Flag = RC_CONTROL_MODE;
#endif
                Standby_Mode = false;

                // S1 下档只请求导航。单独 SP 自瞄没有导航数据，下板停在 NAV_WAIT。
                // 标定保留原人工控制；云台接管与底盘模式独立。
#if !USER_TASK_ENABLE_VISION_CALIBRATION
                Chassis_Control_Mode = BoardLink_Chassis_Mode_NAVIGATION;
#endif

                break;

            default:
                break;
        }

        switch (DR16.Get_Right_Switch())
        {
            case DR16_Switch_Status_UP:
                Algorithm_Fire_Allowed = false;
                Fire_Insurance = false;
                Shoot_Flag = SHOOT_OFF;
                Booster.Feeder_Locked = true;
                break;

            case DR16_Switch_Status_MIDDLE:
                Algorithm_Fire_Allowed = false;   // 中档：只认滚轮
                Fire_Insurance = true;
                Booster.Feeder_Locked = false;
                Shoot_Flag = SHOOT_OFF;
                break;

            case DR16_Switch_Status_DOWN:
                // 下档：锁滚轮，只由算法 fire 0/1 控制拨弹
                Algorithm_Fire_Allowed = true;
                Fire_Insurance = true;
                Booster.Feeder_Locked = true;
                Shoot_Flag = SHOOT_OFF;
                break;

            default:
                break;
        }

#if USER_TASK_ENABLE_GIMBAL_AUTOAIM
        AutoAim_User_Enable = !Standby_Mode;
        AutoAim_Flag = AutoAim_User_Enable && Cached_AutoAim_Valid;
#else
        AutoAim_User_Enable = false;
        AutoAim_Flag = false;
#endif

        return;
    }
#endif

    // ==================== 4. 所有遥控离线：安全待机 ====================
    if (!has_valid_remote)
    {
        Robot_Control_Flag = RC_CONTROL_MODE;
        Standby_Mode = true;

        Fire_Insurance = false;
        Shoot_Flag = SHOOT_OFF;

        AutoAim_User_Enable = false;
        AutoAim_Flag = false;
        AutoAim_Pause_Last_Pressed = false;
        Keymouse_Friction_Last_Pressed = false;
        NUC_AutoFire_User_Enable = false;
    }
}

void Class_Robot::Gimbal_Control()
{
#if USER_TASK_ENABLE_GIMBAL && USER_TASK_ENABLE_VT13_REMOTE
    if (VT13.Get_Status() == VT13_Status_ENABLE)
    {
        Gimbal.Key_Mode_Enable = (Robot_Control_Flag == KEY_CONTROL_MODE);

        if (Standby_Mode)
        {
            Gimbal.Manual_Yaw_Input = 0.0f;
            Gimbal.Manual_Pitch_Input = 0.0f;
            Gimbal.Mouse_X = 0;
            Gimbal.Mouse_Y = 0;
            Gimbal.AutoAim_Enable = false;
            return;
        }

        if (Robot_Control_Flag == RC_CONTROL_MODE)
        {
            /* N 档遥控器模式：VT13 右摇杆 X/Y 分别控制 YAW/PITCH，不叠加鼠标噪声。 */
            Gimbal.Manual_Yaw_Input = VT13.Get_Right_X();
            Gimbal.Manual_Pitch_Input = VT13.Get_Right_Y();
            Gimbal.Mouse_X = 0;
            Gimbal.Mouse_Y = 0;
        }
        else
        {
            /* S 档键鼠模式：云台目标由鼠标主控；摇杆不再覆盖 PITCH。
             * [0x310 yaw isolation 2026-08-01] Mouse_X只进入上板小YAW，
             * 不再通过0x310生成下板底盘角速度；未来大YAW只走0x313统一目标。
             */
            Gimbal.Manual_Yaw_Input = 0.0f;
            Gimbal.Manual_Pitch_Input = 0.0f;
            Gimbal.Mouse_X = static_cast<int16_t>(VT13.Get_Mouse_X() * 32768.0f);
            Gimbal.Mouse_Y = static_cast<int16_t>(VT13.Get_Mouse_Y() * 32768.0f);
        }
        Gimbal.AutoAim_Enable = USER_TASK_ENABLE_GIMBAL_AUTOAIM && AutoAim_Flag && Cached_AutoAim_Valid;
#if USER_TASK_ENABLE_PC_COMMUNICATE || USER_TASK_ENABLE_USB_AUTOAIM
        if (USER_TASK_ENABLE_GIMBAL_AUTOAIM && Cached_AutoAim_Valid)
        {
            Gimbal.AutoAim_Yaw = Cached_AutoAim_Upper_Yaw;
            Gimbal.AutoAim_Pitch = Cached_AutoAim_Pitch;
            Gimbal.AutoAim_Received = true;
        }
        else
        {
            Gimbal.AutoAim_Received = false;
        }
#endif
        return;
    }
#endif

#if USER_TASK_ENABLE_GIMBAL && USER_TASK_ENABLE_DR16_REMOTE
    Gimbal.Key_Mode_Enable = (Robot_Control_Flag == KEY_CONTROL_MODE);
    /* [DR16 small-yaw direction 2026-08-01]
     * Fix: right stick now decreases the left-positive small-yaw coordinate,
     * so a physical right command no longer turns the muzzle left. */
    Gimbal.Manual_Yaw_Input = Standby_Mode ? 0.0f :
        (USER_TASK_DR16_YAW_INPUT_SIGN * DR16.Get_Right_X());
    Gimbal.Manual_Pitch_Input = Standby_Mode ? 0.0f : DR16.Get_Right_Y();
    Gimbal.Mouse_X = 0;
    Gimbal.Mouse_Y = 0;
    Gimbal.AutoAim_Enable = USER_TASK_ENABLE_USB_AUTOAIM && USER_TASK_ENABLE_GIMBAL_AUTOAIM &&
                             AutoAim_Flag && Cached_AutoAim_Valid;
    Gimbal.AutoAim_Received = Gimbal.AutoAim_Enable;
    if (Gimbal.AutoAim_Enable)
    {
        Gimbal.AutoAim_Yaw = Cached_AutoAim_Upper_Yaw;
        Gimbal.AutoAim_Pitch = Cached_AutoAim_Pitch;
    }
#endif
}

void Class_Robot::Dual_Yaw_Control()
{
#if USER_TASK_ENABLE_DUAL_YAW_SHADOW_ALLOCATOR && USER_TASK_ENABLE_GIMBAL && USER_TASK_ENABLE_DM_IMU
    /* [双YAW正式数据路由与小目标请求 2026-08-02]
     * 修改：这里仍是唯一输入汇总点；分配器只向Gimbal提交缓存请求，不能越过Gimbal安全门直接写Target_Yaw。 */
    Struct_Dual_Yaw_Allocator_Input input{};
    const uint32_t now_tick = HAL_GetTick();
    input.standby = Standby_Mode || Gimbal.Get_Homing_Active();
    input.big_yaw_imu_online =
        DM_IMU.Is_Alive(USER_TASK_DUAL_YAW_BIG_IMU_TIMEOUT_MS, now_tick);
    input.small_yaw_feedback_ready = Gimbal.Get_Small_Yaw_Feedback_Ready();
    input.small_yaw_recovery_active = Gimbal.Get_Small_Yaw_Recovery_Active();
    input.small_yaw_recovery_fault = Gimbal.Get_Small_Yaw_Recovery_Fault();
    input.small_yaw_control_synchronized = Gimbal.Get_Small_Yaw_Control_Synchronized();
    input.small_target_override_active = Gimbal.Get_Dual_Yaw_Target_Override_Armed();
    input.lower_state_online = BoardLink_Debug_Info.Big_Yaw_State_Online;
    input.lower_command_ack_recent = BoardLink_Debug_Info.Big_Yaw_Command_Ack_Recent;
    input.manual_yaw_input = Gimbal.Manual_Yaw_Input;
    input.chassis_follow_requested = Chassis_Control_Mode == BoardLink_Chassis_Mode_CHASSIS_FOLLOW;
    input.cruise_requested = USER_TASK_S1_UP_CRUISE &&
        Chassis_Control_Mode == BoardLink_Chassis_Mode_SPIN_CCW;
#if USER_TASK_ENABLE_USB_AUTOAIM
    input.vision_target_valid = !input.chassis_follow_requested && AutoAim_Flag && Cached_AutoAim_Valid && !Standby_Mode;
    input.vision_gun_yaw_target_deg = Cached_AutoAim_Yaw;
#endif
    /* [大YAW启动世界零点路由 2026-08-02]
     * 修改：分配器同时接收传感器原始角和本次启动零点后的角；控制只使用后者，原始角仅供诊断。 */
    input.big_yaw_sensor_total_deg = DM_IMU.Get_Yaw_Total();
    input.big_yaw_startup_zero_raw_deg = DM_IMU.Get_Yaw_Startup_Zero_Raw_Deg();
    input.big_yaw_zeroed_total_deg = DM_IMU.Get_Yaw_From_Startup_Zero_Deg();
    input.big_yaw_zeroed_rate_dps = DM_IMU.Get_Yaw_Rate_Dps();
    input.big_yaw_startup_zero_valid = DM_IMU.Is_Yaw_Startup_Zero_Valid();
    input.big_yaw_coordinate_epoch = DM_IMU.Get_Yaw_Coordinate_Epoch();
    input.small_yaw_feedback_deg = Gimbal.Get_Small_Yaw_Rel_Deg();
    input.lower_state_yaw_actual_mdeg =
        BoardLink_Debug_Info.Rx_Big_Yaw_State.yaw_actual_mdeg;
    input.lower_state_yaw_rate_dps10 =
        BoardLink_Debug_Info.Rx_Big_Yaw_State.yaw_rate_dps10;
    input.lower_state_status = BoardLink_Debug_Info.Rx_Big_Yaw_State.status;
    input.lower_command_ack_lag = BoardLink_Debug_Info.Big_Yaw_Command_Ack_Lag;
    input.lower_state_age_ms = BoardLink_Debug_Info.Rx_Big_Yaw_State_Age_Ms;
    input.small_target_ack_seq = Gimbal.Get_Dual_Yaw_Target_Ack_Seq();
    Dual_Yaw.Update(input);
    Gimbal.Cruise_Pitch_Enable = Dual_Yaw.Cruise_State == Dual_Yaw_Cruise_SCAN;

    /* [双YAW小目标所有权保持 2026-08-02]
     * 新增：每2ms都提交有效或无效请求；无效时仍保持所有权，使IMU掉线不会退回旧YAW积分路径。 */
    Gimbal.Set_Dual_Yaw_Small_Target_Request(
        USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE != 0,
        Dual_Yaw.Small_Target_Override_Requested,
        Dual_Yaw.Small_Yaw_Target_Deg,
        Dual_Yaw.Synchronize_Count,
        Dual_Yaw.Small_Yaw_Relative_Feedforward_Dps);
#else
    /* [双YAW编译关闭回退 2026-08-02]
     * 新增：分配器被关闭时显式归还YAW目标所有权，避免残留请求状态。 */
    Gimbal.Cruise_Pitch_Enable = false;
    Gimbal.Set_Dual_Yaw_Small_Target_Request(false, false, 0.0f, 0U);
#endif
}

void Class_Robot::NUC_AutoFire_Control()
{
#if USER_TASK_ENABLE_PC_COMMUNICATE && USER_TASK_ENABLE_BOOSTER && USER_TASK_ENABLE_NUC_AUTO_FIRE
    static bool auto_fire_cycle_active = false;
    static bool auto_fire_output_active = false;
    static uint32_t cycle_start_tick = 0U;

    const uint32_t now = HAL_GetTick();
    const bool nuc_online = PC_Communicate.Is_Vision_Online(USER_TASK_NUC_AUTO_FIRE_ONLINE_TIMEOUT_MS);
    const uint8_t vision_mode = PC_Communicate.Get_Vision_Mode();
    const float nav_x = PC_Communicate.Get_Linear_X();
    const float nav_y = PC_Communicate.Get_Linear_Y();
    const bool nuc_has_nav_motion = (nav_x > USER_TASK_NUC_AUTO_FIRE_NAV_MIN_ABS) ||
                                    (nav_x < -USER_TASK_NUC_AUTO_FIRE_NAV_MIN_ABS) ||
                                    (nav_y > USER_TASK_NUC_AUTO_FIRE_NAV_MIN_ABS) ||
                                    (nav_y < -USER_TASK_NUC_AUTO_FIRE_NAV_MIN_ABS);
    const bool allow_auto_fire = nuc_online &&
                                 (vision_mode != 0U) &&
                                 nuc_has_nav_motion &&
                                 NUC_AutoFire_User_Enable &&
                                 !Standby_Mode;

    if (!allow_auto_fire)
    {
        auto_fire_cycle_active = false;
        cycle_start_tick = now;
        if (auto_fire_output_active)
        {
            Fire_Insurance = false;
            Shoot_Flag = SHOOT_OFF;
            auto_fire_output_active = false;
        }
        return;
    }

    if (!auto_fire_cycle_active)
    {
        auto_fire_cycle_active = true;
        cycle_start_tick = now;
        auto_fire_output_active = false;
    }

    uint32_t elapsed = now - cycle_start_tick;
    const uint32_t cycle_ms = USER_TASK_NUC_AUTO_FIRE_WAIT_MS + USER_TASK_NUC_AUTO_FIRE_DURATION_MS;

    if (elapsed >= cycle_ms)
    {
        cycle_start_tick = now;
        elapsed = 0U;
        auto_fire_output_active = false;
    }

    if (elapsed >= USER_TASK_NUC_AUTO_FIRE_WAIT_MS)
    {
        Fire_Insurance = true;
        Shoot_Flag = SHOOT_ON;
        auto_fire_output_active = true;
    }
    else if (auto_fire_output_active)
    {
        Shoot_Flag = SHOOT_OFF;
        auto_fire_output_active = false;
    }
#endif
}

void Class_Robot::Booster_Control()
{
#if USER_TASK_ENABLE_BOOSTER
    // 旧 SP 与 V2 的请求已分别解码，S2 授权和整机安全门保持独立。
    Booster.Algorithm_Fire_Request = !Standby_Mode && Algorithm_Fire_Allowed && AutoAim_Flag &&
        Cached_AutoAim_Valid && Cached_AutoAim_Fire_Flag == SHOOT_ON;
    // Timestamp the accepted request here, before the feeder control stage.
    Booster.Update_Fire_Delay_Detection(!Standby_Mode && Fire_Insurance);
    if (Standby_Mode)
    {
        Booster.Fire_Insurance = false;
        Booster.Shoot_Flag = SHOOT_OFF;
        Booster.Feeder_Locked = true;
        Booster.Feeder_Wheel_Input = 0.0f;
    }
    else
    {
        Booster.Fire_Insurance = Fire_Insurance;
        Booster.Shoot_Flag = Shoot_Flag;

#if USER_TASK_ENABLE_VT13_REMOTE
        if (VT13.Get_Status() == VT13_Status_ENABLE)
        {
            /* VT13 下上板拨弹盘由 Shoot_Flag 控制：
             * N 档由拨盘阈值决定，S 档由鼠标左键决定。
             * 因此这里锁定 wheel 分支，避免 S 档鼠标滚轮被上板当作拨弹盘输入。
             */
            Booster.Feeder_Locked = true;
            Booster.Feeder_Wheel_Input = (Robot_Control_Flag == RC_CONTROL_MODE) ? VT13.Get_Wheel() : 0.0f;
            return;
        }
#endif
#if USER_TASK_ENABLE_DR16_REMOTE
        if (DR16.Get_Status() == DR16_Status_ENABLE)
        {
            Booster.Feeder_Wheel_Input = DR16.Get_Wheel();
        }
        else
#endif
        {
            Booster.Feeder_Wheel_Input = 0.0f;
        }
    }
#endif
}

void Class_Robot::Handle_Standby_Gimbal_State()
{
#if USER_TASK_ENABLE_GIMBAL
    Gimbal.Set_Standby_Mode(Standby_Mode);

    if (Standby_Mode)
    {
        if (Pitch_Motor_Enabled)
        {
            Gimbal.Reset_Pitch_Soft_Home();
            Gimbal.Pitch_Motor.Disable();
            Pitch_Motor_Enabled = false;
        }
    }
    else
    {
#if USER_TASK_ENABLE_MOTOR_OUTPUT && USER_TASK_ENABLE_MOTOR_PITCH_4310
        if (!Pitch_Motor_Enabled)
        {
            Gimbal.Reset_Pitch_Soft_Home();
            Gimbal.Pitch_Motor.Enable();
            Pitch_Motor_Enabled = true;
        }
#endif
    }
#endif
}

void Class_Robot::TIM_2ms_Control_Callback()
{
    Refresh_AutoAim_Cache();
    Gimbal_Control();
    NUC_AutoFire_Control();
    Booster_Control();
    Handle_Standby_Gimbal_State();
    /* [双YAW小目标接管调度 2026-08-02]
     * 修改：遥控/待机仲裁后生成请求，随后同一2ms周期由Gimbal刷新反馈、完成握手并执行安全门。 */
    Dual_Yaw_Control();
}

void Class_Robot::TIM_5ms_Big_Yaw_Command_Send_Callback()
{
    /* [大YAW正式命令路由 2026-08-02]
     * 修改：0x313只发送分配器经过运行时安全仲裁后的真实下发量；握手期为当前反馈HOLD，
     * 只有0x315确认armed/output/ACK后才可能发送FOLLOW，禁止旧自瞄或未确认预览绕过安全门。 */
    Board_Link.Send_Big_Yaw_Command(
        static_cast<float>(Dual_Yaw.Big_Yaw_Command_Tx_Target_Total_Deg),
        Dual_Yaw.Big_Yaw_Command_Tx_Rate_Dps,
        Dual_Yaw.Command_Tx_Mode);
}

void Class_Robot::TIM_10ms_PC_Communication_Callback()
{
#if USER_TASK_ENABLE_PC_COMMUNICATE && USER_TASK_ENABLE_GIMBAL
    const bool shoot_active = (Shoot_Flag != SHOOT_OFF);
    if (shoot_active && !PC_Last_Shoot_Active)
    {
        ++PC_Bullet_Count;
    }
    PC_Last_Shoot_Active = shoot_active;

    float bullet_speed = Referee.Shoot_Data.initial_speed;
    if (bullet_speed <= 0.01f)
    {
        bullet_speed = static_cast<float>(Booster.Shoot_Speed);
    }

    PC_Communicate.Output_GimbalToVision(Gimbal.Get_Output_Quaternion_For_PC(),
                                         Gimbal.Get_Output_Yaw_For_PC(),
                                         Gimbal.Get_Output_Pitch_For_PC(),
                                         bullet_speed,
                                         PC_Bullet_Count);
#endif
}

void Class_Robot::TIM_1ms_Calculate_Callback()
{
#if USER_TASK_ENABLE_BOARD_IMU
    // 温控断流检查不依赖 Update 成功，也不依赖遥控器/云台是否使能。
    Board_IMU.Heater_Safety_Tick();
#endif
#if USER_TASK_ENABLE_VT13_REMOTE
    VT13.TIM_1ms_Calculate_PeriodElapsedCallback();
#endif

    static uint8_t div2 = 0;
    static uint8_t div10 = 0;
    static uint8_t imu_div = 0;
    static uint8_t board_imu_div = 0;

    ++div2;
    ++div10;
    ++imu_div;
    ++board_imu_div;

#if USER_TASK_ENABLE_BOARD_IMU && BOARD_IMU_ENABLE_UPDATE_IN_CONTROL_TICK
    /* 参考 easytan-Sentry 的 1ms IMU 节拍：在云台计算前刷新 IMU，
     * 让 PITCH 的角度反馈和角速度反馈尽量使用同一批新数据。
     */
    if (board_imu_div >= BOARD_IMU_LOOP_UPDATE_PERIOD_MS)
    {
        board_imu_div = 0;
        if (Board_IMU.Is_Init_OK())
        {
            Board_IMU.Update();
        }
    }
#endif

    if (div2 >= 2U)
    {
        div2 = 0;
        /* [手眼标定USB 2026-10-06] 先取本周期新姿态再非阻塞上报；
         * 不依赖遥控器使能、不等待视觉下行、不改变后续云台控制顺序。 */
#if USER_TASK_ENABLE_VISION_CALIBRATION
        const Struct_Board_IMU_Attitude_Snapshot attitude = Board_IMU.Read_Attitude_Snapshot();
        Vision_Calibration.On_Sample(attitude.q, attitude.valid, attitude.sequence,
                                     attitude.update_tick, HAL_GetTick());
#elif USER_TASK_ENABLE_USB_AIM_SP
        // 仅单独自瞄保留原 SP 上行。V2 尚未定义上行命令码。
        const Struct_Board_IMU_Attitude_Snapshot attitude = Board_IMU.Read_Attitude_Snapshot();
        float bullet_speed = Referee.Shoot_Data.initial_speed;
        if (!VisionUsbProtocol::Finite(bullet_speed) || bullet_speed <= 0.01f)
            bullet_speed = static_cast<float>(Booster.Shoot_Speed);
        // 识别接口始终开放，不受S1/S2、巡航或是否已有目标影响。
        const uint8_t vision_mode = 1U;
        Vision_USB.On_Sample(attitude.q, attitude.valid, attitude.sequence,
                             attitude.update_tick, HAL_GetTick(), vision_mode, bullet_speed);
#endif
        TIM_2ms_Control_Callback();
#if USER_TASK_ENABLE_GIMBAL
        Gimbal.TIM_Calculate_PeriodElapsedCallback();
#endif
#if USER_TASK_ENABLE_BOOSTER
        Booster.TIM_Calculate_PeriodElapsedCallback();
#endif
    }


    if (div10 >= 10U)
    {
        div10 = 0;
        TIM_10ms_Control_Callback();
    }

#if USER_TASK_ENABLE_DM_IMU
    if (imu_div >= 2U)
    {
        imu_div = 0;
        DM_IMU.Request_Euler();
    }
    // Acceleration request every 10ms, on an odd tick between existing Euler requests.
    static uint8_t accel_div = 0U;
    if (++accel_div >= 10U) accel_div = 0U;
    if (accel_div == 3U) DM_IMU.Request_Accel();
#endif

#if USER_TASK_ENABLE_BOARD_IMU && !BOARD_IMU_ENABLE_UPDATE_IN_CONTROL_TICK
    if (board_imu_div >= BOARD_IMU_LOOP_UPDATE_PERIOD_MS)
    {
        board_imu_div = 0;
        /* 主循环更新模式下，这里仅保留分频计数，不阻塞控制回调。 */
    }
#endif
}

void Class_Robot::TIM_10ms_Control_Callback()
{
    Status_Control();

    /* [0x310整机状态唯一真值源 2026-08-02]
     * 修复：本地小YAW与下板大YAW统一服从本次Status_Control仲裁结果；
     * BoardLink不再独立读取拨杆生成第二套待机状态，遥控离线也会明确发布0。 */
    const uint8_t resolved_robot_status = Standby_Mode ?
        static_cast<uint8_t>(VT13_Mode_Switch_C) :
        ((Robot_Control_Flag == KEY_CONTROL_MODE) ?
            static_cast<uint8_t>(VT13_Mode_Switch_S) :
            static_cast<uint8_t>(VT13_Mode_Switch_N));
    /* [S1上档逆时针自转 2026-09-13]
     * 修改：同一次10ms仲裁发布状态与底盘模式，UP发运行状态1+自转模式1，离线仍发状态0。 */
    Board_Link.Set_Resolved_Robot_Status(resolved_robot_status, Chassis_Control_Mode);
}
