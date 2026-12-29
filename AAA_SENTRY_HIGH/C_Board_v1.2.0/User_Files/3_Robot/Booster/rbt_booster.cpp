/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_booster.cpp
  * @brief          : 发射机构控制实现。
  * @date           : 2026/4/13
  * @version        : v1.2
  ******************************************************************************
  * @attention      : 本版控制的核心目标不是“为了某一套机构硬写死”，而是：
  *                   在相同构型下，后续只需要改参数就能适配新的发射机构。
  *
  *                   固定控制架构：
  *                   1. 启动：目标斜坡 + 独立启动补偿 + 启动同步补偿；
  *                   2. 稳态：速度 PI + 小前馈 + 稳态 trim + 稳态同步补偿；
  *                   3. 停机：硬刹车 -> 中高速比例刹车 -> 低速收尾；
  *                   4. 释放：接近 0 或轻微过零后立即释放，避免来回抽动。
  *
  *                   调试原则：
  *                   - “开始不同步”优先调启动补偿和启动同步；
  *                   - “稳态差几 rpm”优先调前馈、trim、稳态同步；
  *                   - “停机小尾巴长”优先调 Final Catch 和 Release_RPM；
  *                   - 只有在整体都偏软/偏慢时，才回头加 PI 或限流。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "rbt_booster.h"
#include "task_config.h"
#include "drv_can.h"
#include <math.h>

namespace
{
/* 实物左右与旧代码相反：左摩擦轮=ID6(0x206)，右摩擦轮=ID8(0x208)。
 * 本补丁把拨弹盘 2006 临时改为 ID1(反馈 0x201)，用于验证最高反馈优先级。
 * 这些槽位只用于清零/调试，不影响电机类根据 ID 自动分配发送缓冲。
 */
static constexpr uint8_t CAN1_SLOT_FRICTION_LEFT_H = USER_TASK_CAN1_0X1FF_FRICTION_LEFT_SLOT;
static constexpr uint8_t CAN1_SLOT_FRICTION_LEFT_L = USER_TASK_CAN1_0X1FF_FRICTION_LEFT_SLOT + 1U;
static constexpr uint8_t CAN1_SLOT_FEEDER_200_H = USER_TASK_CAN1_0X200_FEEDER_SLOT;
static constexpr uint8_t CAN1_SLOT_FEEDER_200_L = USER_TASK_CAN1_0X200_FEEDER_SLOT + 1U;
static constexpr uint8_t CAN1_SLOT_FEEDER_OLD_H = USER_TASK_CAN1_0X1FF_FEEDER_OLD_SLOT;
static constexpr uint8_t CAN1_SLOT_FEEDER_OLD_L = USER_TASK_CAN1_0X1FF_FEEDER_OLD_SLOT + 1U;
static constexpr uint8_t CAN1_SLOT_FRICTION_RIGHT_H = USER_TASK_CAN1_0X1FF_FRICTION_RIGHT_SLOT;
static constexpr uint8_t CAN1_SLOT_FRICTION_RIGHT_L = USER_TASK_CAN1_0X1FF_FRICTION_RIGHT_SLOT + 1U;
static constexpr float C620_CAN_CURRENT_MAX_A = 20.0f;

static inline void Clear_Feeder_CAN_Output()
{
    // 新 ID1 输出槽位：CAN1 0x200 的 DATA[0:1]
    CAN1_0x200_Tx_Data[CAN1_SLOT_FEEDER_200_H] = 0;
    CAN1_0x200_Tx_Data[CAN1_SLOT_FEEDER_200_L] = 0;

    // 旧 ID7 输出槽位：CAN1 0x1FF 的 DATA[4:5]。同时清零，防止旧命令残留。
    CAN1_0x1ff_Tx_Data[CAN1_SLOT_FEEDER_OLD_H] = 0;
    CAN1_0x1ff_Tx_Data[CAN1_SLOT_FEEDER_OLD_L] = 0;
}
}

float Class_Booster::Clamp_Float(const float value, const float min_value, const float max_value)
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

float Class_Booster::Ramp_Towards(const float now, const float target, const float step)
{
    if (now < target - step)
    {
        return now + step;
    }
    if (now > target + step)
    {
        return now - step;
    }
    return target;
}

float Class_Booster::Sign_Float(const float value)
{
    if (value > 0.0f)
    {
        return 1.0f;
    }
    if (value < 0.0f)
    {
        return -1.0f;
    }
    return 0.0f;
}

int8_t Class_Booster::Sign_Int(const float value)
{
    if (value > 0.0f)
    {
        return 1;
    }
    if (value < 0.0f)
    {
        return -1;
    }
    return 0;
}

void Class_Booster::Init()
{
    /* 实物接线：左摩擦轮 ID6，拨弹盘临时改 ID1，右摩擦轮 ID8。 */
    Motor_Friction_Left.Init(&hcan1, USER_TASK_DJI_ID_FRICTION_LEFT, Motor_DJI_Control_Method_CURRENT);
    Motor_Feeder.Init(&hcan1, USER_TASK_DJI_ID_FEEDER_2006, Motor_DJI_Control_Method_CURRENT);
    Motor_Friction_Right.Init(&hcan1, USER_TASK_DJI_ID_FRICTION_RIGHT, Motor_DJI_Control_Method_CURRENT);

    PID_Friction_Right.Init(Friction_Right_PID_Kp, Friction_Right_PID_Ki, 0.0f, 0.0f,
                            Friction_Right_PID_I_Out_Max, Friction_Current_Steady_Max,
                            0.002f, 3.0f,
                            20.0f, 140.0f,
                            100.0f);
    PID_Friction_Left.Init(Friction_Left_PID_Kp, Friction_Left_PID_Ki, 0.0f, 0.0f,
                           Friction_Left_PID_I_Out_Max, Friction_Current_Steady_Max,
                           0.002f, 3.0f,
                           20.0f, 140.0f,
                           100.0f);

    /* 拨弹 2006：速度单位是 M2006 P36 减速箱输出轴 rad/s。
     * 目标速度在 rbt_booster.h 中降到 15rad/s 左右，最大电流单独限制，
     * 便于关闭摩擦轮时安全调试正拨/反拨。
     */
    PID_Feeder.Init(1.7f, 0.0005f, 0.0f, 0.0f, 0.0f, Feeder_Current_Max_A, 0.002f);

    Feeder_Wheel_Filtered = 0.0f;
    Feeder_Wheel_Input = 0.0f;
    Friction_Enable_Delay_Count = 0;
}

void Class_Booster::Update_Fire_Delay_Detection(bool friction_enabled)
{
    // Preserve PRIMASK: this can run in the scheduler or an interrupt context.
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    Fire_Delay.Update(Algorithm_Fire_Request,
        friction_enabled && USER_TASK_ENABLE_MOTOR_OUTPUT &&
        fabsf(static_cast<float>(Shoot_Speed)) >= Class_Fire_Delay::Threshold_RPM,
        HAL_GetTick());
    __set_PRIMASK(irq_mask);
}

void Class_Booster::On_Friction_Feedback(uint8_t wheel)
{
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const float rpm = wheel == 0U ? Motor_Friction_Left.Get_Now_RPM()
                                 : Motor_Friction_Right.Get_Now_RPM();
    Fire_Delay.On_Feedback(wheel, rpm, HAL_GetTick());
    __set_PRIMASK(irq_mask);
}

void Class_Booster::TIM_Calculate_PeriodElapsedCallback()
{
    Update_Fire_Delay_Detection(Fire_Insurance);
#if !USER_TASK_ENABLE_MOTOR_OUTPUT
    Target_Friction_Right = 0;
    Target_Friction_Left = 0;
    Target_Friction_Right_Command = 0.0f;
    Target_Friction_Left_Command = 0.0f;
    Friction_Right_Current_Command = 0.0f;
    Friction_Left_Current_Command = 0.0f;
    Friction_Stop_Kick_Remain_Debug = 0;
    Friction_Stop_State_Right = 0;
    Friction_Stop_State_Left = 0;
    Friction_Stop_Settle_Count_Right = 0;
    Friction_Stop_Settle_Count_Left = 0;
    Friction_Enable_Delay_Count = 0;
    Feeder_Wheel_Filtered = 0.0f;

    Motor_Friction_Right.Set_Target_Current(0.0f);
    Motor_Friction_Left.Set_Target_Current(0.0f);
    Motor_Feeder.Set_Target_Current(0.0f);

    CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_RIGHT_H] = 0;
    CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_RIGHT_L] = 0;
    Clear_Feeder_CAN_Output();
    CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_LEFT_H] = 0;
    CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_LEFT_L] = 0;
    return;
#endif

    const float right_now_rpm = Motor_Friction_Right.Get_Now_Filter_RPM();
    const float left_now_rpm = Motor_Friction_Left.Get_Now_Filter_RPM();

    Friction_Stop_State_Right = 0;
    Friction_Stop_State_Left = 0;

    if (!Prev_Fire_Insurance && Fire_Insurance)
    {
        Friction_Enable_Delay_Count = 0;
        Feeder_Wheel_Filtered = 0.0f;
        PID_Feeder.Reset();
    }
    else if (Prev_Fire_Insurance && !Fire_Insurance)
    {
        Friction_Stop_Kick_Remain = Friction_Stop_Kick_Cycles;
        Friction_Stop_Entry_Sign_Right = Sign_Int(right_now_rpm);
        Friction_Stop_Entry_Sign_Left = Sign_Int(left_now_rpm);
        Friction_Stop_Settle_Count_Right = 0;
        Friction_Stop_Settle_Count_Left = 0;
        Friction_Enable_Delay_Count = 0;
        Feeder_Wheel_Filtered = 0.0f;
        PID_Friction_Right.Reset();
        PID_Friction_Left.Reset();
        PID_Feeder.Reset();
    }
    Prev_Fire_Insurance = Fire_Insurance;

    if (!Fire_Insurance)
    {
        Target_Friction_Right = 0;
        Target_Friction_Left = 0;
        Target_Friction_Right_Command = 0.0f;
        Target_Friction_Left_Command = 0.0f;
        Target_Feeder = 0.0f;
        Friction_Enable_Delay_Count = 0;
        Feeder_Wheel_Filtered = 0.0f;

#if USER_TASK_ENABLE_FEEDER_WITHOUT_FRICTION
        const bool feeder_debug_active = (Shoot_Flag == 1U) || (Shoot_Flag == 2U);
#else
        const bool feeder_debug_active = false;
#endif
        if (feeder_debug_active)
        {
            Target_Feeder = (Shoot_Flag == 2U) ?  static_cast<float>(Shoot_Frequency)
                                               : -static_cast<float>(Shoot_Frequency);
        }

        PID_Feeder.Set_Out_Max(Feeder_Current_Max_A);
        PID_Feeder.Set_Target(Target_Feeder);
        PID_Feeder.Set_Now(Motor_Feeder.Get_Now_Omega());
        PID_Feeder.TIM_Calculate_PeriodElapsedCallback();
        float brake_feeder = Clamp_Float(PID_Feeder.Get_Out(), -Feeder_Current_Max_A, Feeder_Current_Max_A);
        if ((!feeder_debug_active) && fabsf(Motor_Feeder.Get_Now_Omega()) < 0.6f)
        {
            brake_feeder = 0.0f;
        }

        const float kick_limit = Clamp_Float(Friction_Stop_Kick_Current, 0.0f, C620_CAN_CURRENT_MAX_A);
        const float normal_brake_limit = Clamp_Float(Friction_Current_Brake_Max, 0.0f, C620_CAN_CURRENT_MAX_A);

        auto calc_stop_current = [&](const float now_rpm,
                                     const int8_t entry_sign,
                                     uint8_t &state,
                                     uint8_t &settle_count) -> float
        {
            const float abs_rpm = fabsf(now_rpm);
            const int8_t now_sign = Sign_Int(now_rpm);

            /*
             * 低速接近 0 时不要立刻释放，而是先连续若干个周期都满足“接近 0 / 轻微过零”
             * 才真正撤掉电流。这样可以明显缩短关轮后的小尾巴，尤其是右轮那种
             * 过零后还会继续漂几 rpm 的情况。
             */
            const bool near_zero = (abs_rpm <= Friction_Stop_Release_RPM);
            const bool crossed_zero_small = ((entry_sign != 0) && (now_sign != 0) && (now_sign != entry_sign) &&
                                             (abs_rpm <= (Friction_Stop_Release_RPM * 1.5f)));
            if (near_zero || crossed_zero_small)
            {
                if (settle_count < Friction_Stop_Settled_Cycles)
                {
                    settle_count++;
                }
            }
            else
            {
                settle_count = 0;
            }

            if (settle_count >= Friction_Stop_Settled_Cycles)
            {
                state = 0;
                return 0.0f;
            }

            /*
             * 第一阶段：硬刹车。
             * 进入条件：
             * 1. 停机刚开始的限定时间窗口内；
             * 2. 当前转速仍高于需要维持硬刹车的门限。
             */
            if ((Friction_Stop_Kick_Remain > 0) && (abs_rpm > Friction_Stop_Kick_Hold_RPM))
            {
                state = 1;
                return -kick_limit * Sign_Float(now_rpm);
            }

            /*
             * 第二阶段：中高速比例刹车。
             * 用较强比例，把速度尽快从中高速拉下来。
             */
            if (abs_rpm > Friction_Stop_Hard_Brake_RPM)
            {
                state = 2;
                return -(Friction_Stop_Min_Brake_Current + Friction_Stop_Soft_Brake_Kp * abs_rpm) * Sign_Float(now_rpm);
            }

            /*
             * 第三阶段：低速收尾。
             * 用较小且可限幅的比例刹车，只解决“小尾巴太长”，
             * 不能过大，否则会在零点附近来回抽动。
             */
            state = 3;
            float catch_current = Friction_Stop_Final_Catch_Kp * abs_rpm;
            catch_current = Clamp_Float(catch_current, 0.0f, Friction_Stop_Final_Catch_Max_Current);
            return -catch_current * Sign_Float(now_rpm);
        };

        float right_current_cmd_ctrl = calc_stop_current(right_now_rpm,
                                                         Friction_Stop_Entry_Sign_Right,
                                                         Friction_Stop_State_Right,
                                                         Friction_Stop_Settle_Count_Right);
        float left_current_cmd_ctrl = calc_stop_current(left_now_rpm,
                                                        Friction_Stop_Entry_Sign_Left,
                                                        Friction_Stop_State_Left,
                                                        Friction_Stop_Settle_Count_Left);

        /*
         * 停机同步补偿：
         * 只在两边都还没有过零、且都处于中高速减速时介入。
         * 谁的绝对转速更大，就给谁更多刹车，另一侧少一点刹车，
         * 这样“停下过程”看起来会更同步。
         */
        const bool right_same_direction = ((Friction_Stop_Entry_Sign_Right != 0) &&
                                           (Sign_Int(right_now_rpm) == Friction_Stop_Entry_Sign_Right));
        const bool left_same_direction = ((Friction_Stop_Entry_Sign_Left != 0) &&
                                          (Sign_Int(left_now_rpm) == Friction_Stop_Entry_Sign_Left));
        if (right_same_direction && left_same_direction &&
            (fabsf(right_now_rpm) > Friction_Stop_Sync_Enable_RPM) &&
            (fabsf(left_now_rpm) > Friction_Stop_Sync_Enable_RPM))
        {
            const float stop_sync_error = fabsf(right_now_rpm) - fabsf(left_now_rpm);
            const float stop_sync_current = Clamp_Float(stop_sync_error * Friction_Stop_Sync_Kp,
                                                        -Friction_Stop_Sync_Max_Current,
                                                        Friction_Stop_Sync_Max_Current);

            right_current_cmd_ctrl += -Sign_Float(right_now_rpm) * stop_sync_current;
            left_current_cmd_ctrl += Sign_Float(left_now_rpm) * stop_sync_current;
        }

        if (Friction_Stop_Kick_Remain > 0)
        {
            Friction_Stop_Kick_Remain--;
        }
        Friction_Stop_Kick_Remain_Debug = Friction_Stop_Kick_Remain;

        right_current_cmd_ctrl = Clamp_Float(right_current_cmd_ctrl, -normal_brake_limit, normal_brake_limit);
        left_current_cmd_ctrl = Clamp_Float(left_current_cmd_ctrl, -normal_brake_limit, normal_brake_limit);

        Friction_Right_Current_Command = right_current_cmd_ctrl * Friction_Right_Current_Sign;
        Friction_Left_Current_Command = left_current_cmd_ctrl * Friction_Left_Current_Sign;

        Motor_Friction_Right.Set_Target_Current(Friction_Right_Current_Command);
        Motor_Friction_Left.Set_Target_Current(Friction_Left_Current_Command);
        Motor_Feeder.Set_Target_Current(brake_feeder);

        Motor_Friction_Right.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        Motor_Friction_Left.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        Motor_Feeder.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);

        Motor_Friction_Right.TIM_Calculate_PeriodElapsedCallback();
        Motor_Friction_Left.TIM_Calculate_PeriodElapsedCallback();
        Motor_Feeder.TIM_Calculate_PeriodElapsedCallback();

        if ((!feeder_debug_active) && (Friction_Right_Current_Command == 0.0f) && (Friction_Left_Current_Command == 0.0f) && (brake_feeder == 0.0f))
        {
            PID_Friction_Right.Reset();
            PID_Friction_Left.Reset();
            PID_Feeder.Reset();
            CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_RIGHT_H] = 0;
            CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_RIGHT_L] = 0;
            Clear_Feeder_CAN_Output();
            CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_LEFT_H] = 0;
            CAN1_0x1ff_Tx_Data[CAN1_SLOT_FRICTION_LEFT_L] = 0;
        }
        return;
    }

    Friction_Stop_Kick_Remain = 0;
    Friction_Stop_Kick_Remain_Debug = 0;
    Friction_Stop_Settle_Count_Right = 0;
    Friction_Stop_Settle_Count_Left = 0;

    const float desired_speed_abs = Clamp_Float(fabsf(static_cast<float>(Shoot_Speed)), 0.0f, Friction_Speed_Max_RPM);
    const float right_target_cmd = desired_speed_abs * Sign_Float(Friction_Right_Target_Sign == 0.0f ? 1.0f : Friction_Right_Target_Sign);
    const float left_target_cmd = desired_speed_abs * Sign_Float(Friction_Left_Target_Sign == 0.0f ? 1.0f : Friction_Left_Target_Sign);
    Target_Friction_Right = static_cast<int16_t>(right_target_cmd);
    Target_Friction_Left = static_cast<int16_t>(left_target_cmd);

    Target_Friction_Right_Command = Ramp_Towards(Target_Friction_Right_Command,
                                                 right_target_cmd,
                                                 Friction_Target_Ramp_Step_RPM);
    Target_Friction_Left_Command = Ramp_Towards(Target_Friction_Left_Command,
                                                left_target_cmd,
                                                Friction_Target_Ramp_Step_RPM);

    const uint16_t feeder_delay_cycles = static_cast<uint16_t>(Friction_Enable_To_Feeder_Delay_ms / 2U);
    if (Friction_Enable_Delay_Count < feeder_delay_cycles)
    {
        Friction_Enable_Delay_Count++;
    }

    const float wheel_input_clamped = Clamp_Float(Feeder_Wheel_Input, -1.0f, 1.0f);
    const float wheel_alpha = Clamp_Float(Feeder_Wheel_Filter_Alpha, 0.0f, 1.0f);
    Feeder_Wheel_Filtered += wheel_alpha * (wheel_input_clamped - Feeder_Wheel_Filtered);

    Target_Feeder = 0.0f;
    const float feeder_speed_abs = fabsf(static_cast<float>(Shoot_Frequency));
    const bool feeder_delay_ready = (Friction_Enable_Delay_Count >= feeder_delay_cycles);
    const float wheel_threshold = Clamp_Float(Feeder_Wheel_Threshold, 0.0f, 1.0f);

    if (Algorithm_Fire_Request)
    {
        // 使用既有摩擦轮起转等待，不经过滚轮分支，不改变正向拨弹符号。
        Feeder_Wheel_Filtered = 0.0f;
        if (feeder_delay_ready)
            Target_Feeder = -Feeder_Forward_Sign * feeder_speed_abs;
    }
    else if ((!Feeder_Locked) && feeder_delay_ready)
    {
        if (Feeder_Wheel_Filtered > wheel_threshold)
        {
            Target_Feeder = Feeder_Forward_Sign * feeder_speed_abs;
        }
        else if (Feeder_Wheel_Filtered < -wheel_threshold)
        {
            Target_Feeder = -Feeder_Forward_Sign * feeder_speed_abs;
        }
    }
    else
    {
        switch (Shoot_Flag)
        {
            case 1:
                Target_Feeder = static_cast<float>(-Shoot_Frequency);
                break;
            case 2:
                Target_Feeder = static_cast<float>(Shoot_Frequency);
                break;
            default:
                Target_Feeder = 0.0f;
                break;
        }
    }

    const float error_right = Target_Friction_Right_Command - right_now_rpm;
    const float error_left = Target_Friction_Left_Command - left_now_rpm;
    const float abs_error_right = fabsf(error_right);
    const float abs_error_left = fabsf(error_left);
    const float current_limit = ((abs_error_right > Friction_Spinup_Error_Threshold_RPM) ||
                                 (abs_error_left > Friction_Spinup_Error_Threshold_RPM))
                                    ? Friction_Current_Spinup_Max
                                    : Friction_Current_Steady_Max;

    PID_Friction_Right.Set_Out_Max(current_limit);
    PID_Friction_Right.Set_Target(Target_Friction_Right_Command);
    PID_Friction_Right.Set_Now(right_now_rpm);
    PID_Friction_Right.TIM_Calculate_PeriodElapsedCallback();

    PID_Friction_Left.Set_Out_Max(current_limit);
    PID_Friction_Left.Set_Target(Target_Friction_Left_Command);
    PID_Friction_Left.Set_Now(left_now_rpm);
    PID_Friction_Left.TIM_Calculate_PeriodElapsedCallback();

    PID_Feeder.Set_Out_Max(Feeder_Current_Max_A);
    PID_Feeder.Set_Target(Target_Feeder);
    PID_Feeder.Set_Now(Motor_Feeder.Get_Now_Omega());
    PID_Feeder.TIM_Calculate_PeriodElapsedCallback();

    const float right_target_abs = fabsf(Target_Friction_Right_Command);
    const float left_target_abs = fabsf(Target_Friction_Left_Command);
    const float right_now_aligned = right_now_rpm * Sign_Float(Target_Friction_Right_Command);
    const float left_now_aligned = left_now_rpm * Sign_Float(Target_Friction_Left_Command);
    const bool right_need_accel = (right_target_abs > 1.0f) && (right_now_aligned < (right_target_abs - Friction_Ready_Error_RPM));
    const bool left_need_accel = (left_target_abs > 1.0f) && (left_now_aligned < (left_target_abs - Friction_Ready_Error_RPM));
    const bool right_spinup_zone = right_need_accel && (right_now_aligned < Friction_Spinup_Enable_RPM);
    const bool left_spinup_zone = left_need_accel && (left_now_aligned < Friction_Spinup_Enable_RPM);

    /*
     * 只有在“当前输出方向确实是在把轮子往目标方向继续拉”时，
     * 才允许前馈 / trim / 启动补偿参与。
     *
     * 这样做的目的是解决：
     * 1. 已经接近甚至略微超过目标时，前馈和 trim 还继续同向推；
     * 2. 启动补偿拖到后半段，造成二次加速和持续过冲。
     */
    const bool right_forward_drive = (right_target_abs > 1.0f) && ((error_right * Target_Friction_Right_Command) > 0.0f);
    const bool left_forward_drive = (left_target_abs > 1.0f) && ((error_left * Target_Friction_Left_Command) > 0.0f);

    /*
     * 前馈和 trim 只在运行态参与，且只做“小修正”，不能代替闭环；
     * 一旦已经过目标或不再需要继续拉升，这几项就必须立刻退出。
     */
    const float right_target_sign = Sign_Float(Target_Friction_Right_Command);
    const float left_target_sign = Sign_Float(Target_Friction_Left_Command);
    const float ff_right = right_forward_drive ? (Friction_Right_Feedforward_Gain * right_target_abs * right_target_sign) : 0.0f;
    const float ff_left = left_forward_drive ? (Friction_Left_Feedforward_Gain * left_target_abs * left_target_sign) : 0.0f;

    const float run_trim_right = (right_forward_drive && (right_target_abs > 10.0f) && (fabsf(error_right) < (2.0f * Friction_Ready_Error_RPM)))
                                     ? (Friction_Right_Run_Trim_Current * right_target_sign)
                                     : 0.0f;
    const float run_trim_left = (left_forward_drive && (left_target_abs > 10.0f) && (fabsf(error_left) < (2.0f * Friction_Ready_Error_RPM)))
                                    ? (Friction_Left_Run_Trim_Current * left_target_sign)
                                    : 0.0f;

    const float spinup_extra_right = (right_spinup_zone && right_forward_drive) ? (Friction_Right_Spinup_Extra_Current * right_target_sign) : 0.0f;
    const float spinup_extra_left = (left_spinup_zone && left_forward_drive) ? (Friction_Left_Spinup_Extra_Current * left_target_sign) : 0.0f;

    /*
     * 启动同步补偿：谁快就压谁，谁慢就补谁。
     * 统一按“目标方向符号”来决定补偿方向，不再假设左轮一定是负转。
     */
    float start_sync_right = 0.0f;
    float start_sync_left = 0.0f;
    if ((right_target_abs > 1.0f) && (left_target_abs > 1.0f) &&
        (right_need_accel && left_need_accel) &&
        ((right_now_aligned > Friction_Start_Sync_Enable_RPM) || (left_now_aligned > Friction_Start_Sync_Enable_RPM)))
    {
        const float aligned_diff = right_now_aligned - left_now_aligned;
        const float sync_current = Clamp_Float(Friction_Start_Sync_Kp * aligned_diff,
                                               -Friction_Start_Sync_Max_Current,
                                               Friction_Start_Sync_Max_Current);
        start_sync_right = -right_target_sign * sync_current;
        start_sync_left = +left_target_sign * sync_current;
    }

    /*
     * 稳态同步补偿：只在两边都已经进入高速、且接近目标时抹平最后的小静差。
     */
    float run_sync_right = 0.0f;
    float run_sync_left = 0.0f;
    if ((right_now_aligned > Friction_Run_Sync_Enable_RPM) &&
        (left_now_aligned > Friction_Run_Sync_Enable_RPM) &&
        (fabsf(error_right) < (2.0f * Friction_Ready_Error_RPM)) &&
        (fabsf(error_left) < (2.0f * Friction_Ready_Error_RPM)))
    {
        const float aligned_diff = right_now_aligned - left_now_aligned;
        const float sync_current = Clamp_Float(Friction_Run_Sync_Kp * aligned_diff,
                                               -Friction_Run_Sync_Max_Current,
                                               Friction_Run_Sync_Max_Current);
        run_sync_right = -right_target_sign * sync_current;
        run_sync_left = +left_target_sign * sync_current;
    }

    float right_current_cmd_ctrl = PID_Friction_Right.Get_Out() + ff_right + run_trim_right + spinup_extra_right + start_sync_right + run_sync_right;
    float left_current_cmd_ctrl = PID_Friction_Left.Get_Out() + ff_left + run_trim_left + spinup_extra_left + start_sync_left + run_sync_left;

    const bool right_overshoot = (right_target_abs > 10.0f) && (right_now_aligned > (right_target_abs + Friction_Overshoot_Clear_I_RPM));
    const bool left_overshoot = (left_target_abs > 10.0f) && (left_now_aligned > (left_target_abs + Friction_Overshoot_Clear_I_RPM));
    if (right_overshoot)
    {
        PID_Friction_Right.Reset();
        right_current_cmd_ctrl -= right_target_sign * Clamp_Float(Friction_Overshoot_Brake_Kp * (right_now_aligned - right_target_abs),
                                                                  0.0f,
                                                                  Friction_Overshoot_Brake_Max_Current);
    }
    if (left_overshoot)
    {
        PID_Friction_Left.Reset();
        left_current_cmd_ctrl -= left_target_sign * Clamp_Float(Friction_Overshoot_Brake_Kp * (left_now_aligned - left_target_abs),
                                                                0.0f,
                                                                Friction_Overshoot_Brake_Max_Current);
    }

    right_current_cmd_ctrl = Clamp_Float(right_current_cmd_ctrl, -current_limit, current_limit);
    left_current_cmd_ctrl = Clamp_Float(left_current_cmd_ctrl, -current_limit, current_limit);

    Friction_Right_Current_Command = right_current_cmd_ctrl * Friction_Right_Current_Sign;
    Friction_Left_Current_Command = left_current_cmd_ctrl * Friction_Left_Current_Sign;

    Motor_Friction_Right.Set_Target_Current(Friction_Right_Current_Command);
    Motor_Friction_Left.Set_Target_Current(Friction_Left_Current_Command);
    Motor_Feeder.Set_Target_Current(PID_Feeder.Get_Out());

    Motor_Friction_Right.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
    Motor_Friction_Left.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
    Motor_Feeder.Set_Control_Method(Motor_DJI_Control_Method_CURRENT);

    Motor_Friction_Right.TIM_Calculate_PeriodElapsedCallback();
    Motor_Friction_Left.TIM_Calculate_PeriodElapsedCallback();
    Motor_Feeder.TIM_Calculate_PeriodElapsedCallback();
}
