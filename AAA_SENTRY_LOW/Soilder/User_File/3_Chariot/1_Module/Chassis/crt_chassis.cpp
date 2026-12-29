#include "crt_chassis.h"
#include "chassis_wheel_feedback.h"
#include "chassis_spin_ramp.h"
#include "chassis_body_control.h"

Class_Motor_DJI_C620 motor_x_p;
Class_Motor_DJI_C620 motor_x_m;
Class_Motor_DJI_C620 motor_y_p;
Class_Motor_DJI_C620 motor_y_m;
Class_Motor_DM_Normal motor_yaw;

/* ================== 1. WorldPosition 实现 ================== */

void WorldPosition::init(const int32_t* x_p, const int32_t* x_m, const int32_t* y_p, const int32_t* y_m, Config cfg) {
    m_x_p_ptr = x_p;
    m_x_m_ptr = x_m;
    m_y_p_ptr = y_p;
    m_y_m_ptr = y_m;
    m_cfg = cfg;

    // 距离系数：(2 * PI * r) / (ppr * ratio)
    m_tick_to_dist = (2.0f * PI * m_cfg.wheel_radius) / (m_cfg.ppr * m_cfg.ratio);

    m_x_correction_m = 0.0f;
    m_y_correction_m = 0.0f;
    m_now_angle = 0.0f;

    float32_t init_x_rot = (float32_t)(*m_x_p_ptr + *m_x_m_ptr) * m_tick_to_dist;
    float32_t init_y_rot = (float32_t)(*m_y_p_ptr + *m_y_m_ptr) * m_tick_to_dist;
    m_last_shared_rot_m = (init_x_rot + init_y_rot) * 0.5f;
}

void WorldPosition::reset_origin() {
    // 使用 DSP 库进行浮点转换
    float32_t cur_x = (float32_t)(*m_x_p_ptr + *m_x_m_ptr) * m_tick_to_dist + m_x_correction_m;
    float32_t cur_y = (float32_t)(*m_y_p_ptr + *m_y_m_ptr) * m_tick_to_dist + m_y_correction_m;
    m_last_shared_rot_m = (cur_x + cur_y) * 0.5f;
}

void WorldPosition::update() {
    float32_t cur_x = (float32_t)(*m_x_p_ptr + *m_x_m_ptr) * m_tick_to_dist + m_x_correction_m;
    float32_t cur_y = (float32_t)(*m_y_p_ptr + *m_y_m_ptr) * m_tick_to_dist + m_y_correction_m;

    float32_t dx = cur_x - m_last_shared_rot_m;
    float32_t dy = cur_y - m_last_shared_rot_m;

    float32_t abs_dx, abs_dy, abs_diff;
    arm_abs_f32(&dx, &abs_dx, 1);
    arm_abs_f32(&dy, &abs_dy, 1);

    float32_t diff = dx - dy;
    arm_abs_f32(&diff, &abs_diff, 1);

    float32_t chosen_d_rot = 0.0f;

    // 冗余逻辑与打滑边缘通报
    if (abs_diff > 0.0001f) {
        if (abs_dx <= abs_dy) {
            chosen_d_rot = dx;
            m_y_correction_m += diff;
            if (m_slip_state != Y_SLIPPING) {
//                LOG_WARNING(
//                    "Chassis: Y-Axis slip "
//                    "detected. Syncing to X.");
                m_slip_state = Y_SLIPPING;
            }
        } else {
            chosen_d_rot = dy;
            m_x_correction_m -= diff;
            if (m_slip_state != X_SLIPPING) {
//                LOG_WARNING(
//                    "Chassis: X-Axis slip "
//                    "detected. Syncing to Y.");
                m_slip_state = X_SLIPPING;
            }
        }
    } else {
        chosen_d_rot = (dx + dy) * 0.5f;
        if (m_slip_state != NO_SLIP) {
            //LOG_INFO("Chassis: Slip recovered.");
            m_slip_state = NO_SLIP;
        }
    }

    // 角度更新
    m_now_angle += chosen_d_rot / (2.0f * m_cfg.wheelbase);

    // 角度归一化使用 CMSIS-DSP 逻辑或手动快速逻辑
    while (m_now_angle > PI) m_now_angle -= 2.0f * PI;
    while (m_now_angle < -PI) m_now_angle += 2.0f * PI;

    m_last_shared_rot_m += chosen_d_rot;
}

/* ================== 2. Chassis 实现 ================== */

void Chassis::chassis_init(Class_Motor_DJI_C620& x_p,
                           Class_Motor_DJI_C620& x_m,
                           Class_Motor_DJI_C620& y_p,
                           Class_Motor_DJI_C620& y_m,
					       Class_Motor_DM_Normal& yaw,
                           WorldPosition::Config* cfg_in) {
    m_motors[0] = &x_p;
    m_motors[1] = &x_m;
    m_motors[2] = &y_p;
    m_motors[3] = &y_m;
    m_yaw = &yaw;

    WorldPosition::Config cfg;
    if (cfg_in == nullptr) {
        // 使用 DJI C620 默认参数
        cfg.ppr = (float32_t)x_p.Encoder_Num_Per_Round;
        cfg.ratio = (float32_t)x_p.Get_Gearbox_Rate();
        cfg.wheel_radius = 0.077f;
        cfg.wheelbase = 0.21*0.77f;
    } else {
        cfg = *cfg_in;
    }

    // 初始化推算器
    m_worldPosition.init(&x_p.Get_Rx_Data().Total_Encoder,
                         &x_m.Get_Rx_Data().Total_Encoder,
                         &y_p.Get_Rx_Data().Total_Encoder,
                         &y_m.Get_Rx_Data().Total_Encoder,
                         cfg);

    m_radius = cfg.wheel_radius;
    /* [NUC底盘角速度单位修复 2026-09-07]
     * 新增：保存旋转半径，把NUC的rad/s换成原四轮运动学使用的轮缘m/s，避免把角速度直接当线速度相加。 */
    m_wheelbase = cfg.wheelbase;
    m_gear_ratio = cfg.ratio;
    // 物理量转换系数：V -> Omega
    m_vel_to_omega_coeff = 1.0f / m_radius;

    // 本库Init没有中供版本的K_ff参数，按参数含义迁移，不逐项照抄实参列表。
    m_pid_forward.Init(USER_CHASSIS_BODY_KP, USER_CHASSIS_BODY_KI, USER_CHASSIS_BODY_KD,
                       USER_CHASSIS_BODY_KF, 0.0f, USER_CHASSIS_BODY_TRANSLATION_OUT_MAX,
                       USER_CHASSIS_CONTROL_DT_S);
    m_pid_left.Init(USER_CHASSIS_BODY_KP, USER_CHASSIS_BODY_KI, USER_CHASSIS_BODY_KD,
                    USER_CHASSIS_BODY_KF, 0.0f, USER_CHASSIS_BODY_TRANSLATION_OUT_MAX,
                    USER_CHASSIS_CONTROL_DT_S);
    m_pid_rotation.Init(USER_CHASSIS_BODY_KP, USER_CHASSIS_BODY_KI, USER_CHASSIS_BODY_KD,
                        USER_CHASSIS_BODY_KF, 0.0f, USER_CHASSIS_BODY_ROTATION_OUT_MAX,
                        USER_CHASSIS_CONTROL_DT_S);
    Stop_Body_Control();

    m_IMU.Init(&hcan2, 0x05, 0.2f, 0.4f);
    HAL_Delay(1);
    m_IMU.Set_Active_Mode(false);
}

/**
 * @brief 记录轮电机有效反馈到达时间，由CAN1接收回调在解析完成后调用。
 * @param index 轮组序号0..3，对应x_p/x_m/y_p/y_m；tick为HAL毫秒计数。
 */
void Chassis::Notify_Wheel_Feedback(uint8_t index, uint32_t tick) {
    if (index >= 4U) return;
    m_wheel_feedback_tick[index] = tick;
    m_wheel_feedback_seen |= static_cast<uint8_t>(1U << index);
}

/**
 * @brief 每1ms解算轮速，按3.7/1000m/s²规划平移加减速，计算整车PID并分配电流。
 * @details 无参数；正常零速快速降目标并闭环制动，失能或无效反馈直接写零电流。
 */
void Chassis::TIM_1ms_Calculate_PeriodElapsedCallback() {
    float wheel_omega[4];
    bool wheel_online[4];
    for (uint8_t i = 0U; i < 4U; ++i) {
        const bool received = (m_wheel_feedback_seen & (1U << i)) != 0U;
        const uint32_t last_tick = m_wheel_feedback_tick[i];
        wheel_online[i] = Chassis_Wheel_Feedback::Feedback_Is_Fresh(
            received, HAL_GetTick(), last_tick, USER_CHASSIS_WHEEL_FEEDBACK_TIMEOUT_MS);
        wheel_omega[i] = m_motors[i]->Get_Now_Omega();
    }
    Chassis_Wheel_Feedback_Valid = Chassis_Wheel_Feedback::Estimate_Body_Twist(
        wheel_omega, wheel_online, m_radius, m_wheelbase,
        Chassis_Body_Feedback_Forward_Mps, Chassis_Body_Feedback_Left_Mps,
        Chassis_Body_Feedback_Wz_Rad_S);
    m_IMU_Board.RTOS_IMU_1ms_Sampling_Task();
    m_IMU_Board.RTOS_IMU_1ms_EKF_Callback();
    Big_Yaw_Frame_Transform_Active = false;
    Big_Yaw_Frame_Transform_Blocked = m_is_world_frame &&
        (!Big_Yaw_Frame_Feedback_Valid || !std::isfinite(Big_Yaw_Relative_Angle_Rad) ||
         !std::isfinite(Big_Yaw_Relative_Rate_Rad_S) || !std::isfinite(m_delay_comp_ms));
    if (!m_control_enabled || !Chassis_Wheel_Feedback_Valid || Big_Yaw_Frame_Transform_Blocked ||
        !std::isfinite(m_target_vx) || !std::isfinite(m_target_vy) || !std::isfinite(m_target_vw)) {
        Stop_Body_Control();
        return;
    }

    // 死区仅作用于原始请求，不吞掉随后产生的小斜坡增量。
    const float in_vx = std::fabs(m_target_vx) < m_deadzone ? 0.0f : m_target_vx;
    const float in_vy = std::fabs(m_target_vy) < m_deadzone ? 0.0f : m_target_vy;
    const float in_vw_request = std::fabs(m_target_vw) < m_deadzone ? 0.0f : m_target_vw;
    // 旧LI车体接口X为横向、Y为前向；世界接口则是参考系前向/左向。
    float target_forward = in_vy;
    float target_left = -in_vx;
    if (m_is_world_frame) {
        m_now_angle = Big_Yaw_Relative_Angle_Rad;
        const float angle_predict = m_now_angle + Big_Yaw_Relative_Rate_Rad_S * (m_delay_comp_ms * 0.001f);
        if (!std::isfinite(angle_predict)) {
            Big_Yaw_Frame_Transform_Blocked = true;
            Stop_Body_Control();
            return;
        }
        const float sin_a = arm_sin_f32(angle_predict);
        const float cos_a = arm_cos_f32(angle_predict);
        target_forward = in_vx * cos_a - in_vy * sin_a;
        target_left = in_vx * sin_a + in_vy * cos_a;
        Big_Yaw_Frame_Transform_Active = true;
    }
    m_yaw_ref_ready = false; // 大YAW控制仍由交互层独占。
    m_rotation_ramp_wz_rad_s = Chassis_Spin_Ramp::Step(
        m_rotation_ramp_wz_rad_s, in_vw_request / m_wheelbase,
        m_rotation_ramp_enabled && !Big_Yaw_Frame_Transform_Blocked,
        USER_CHASSIS_SPIN_ACCEL_RAD_S2, USER_CHASSIS_SPIN_DECEL_RAD_S2, USER_CHASSIS_CONTROL_DT_S);
    float in_vw = m_rotation_ramp_wz_rad_s * m_wheelbase;

    const float wheel_speed_max = std::fmax(std::fabs(target_forward), std::fabs(target_left)) + std::fabs(in_vw);
    if (!std::isfinite(wheel_speed_max)) {
        Stop_Body_Control();
        return;
    }
    // 先限制最终请求，再做平移斜坡，避免事后统一缩放绕过平移加减速规划。
    const float target_scale = wheel_speed_max > USER_CHASSIS_WHEEL_SPEED_MAX_MPS ?
        USER_CHASSIS_WHEEL_SPEED_MAX_MPS / wheel_speed_max : 1.0f;
    target_forward *= target_scale;
    target_left *= target_scale;
    in_vw *= target_scale;
    if (!Chassis_Body_Control::Step_Translation(m_translation_forward_mps, m_translation_left_mps,
            target_forward, target_left, USER_CHASSIS_TRANSLATION_ACCEL_MPS2,
            USER_CHASSIS_TRANSLATION_DECEL_MPS2, USER_CHASSIS_CONTROL_DT_S)) {
        Stop_Body_Control();
        return;
    }
    // 平移减速期间仍可能占用轮速余量；限制旋转分量，不突然截断平移规划。
    const float rotation_margin = std::fmax(0.0f, USER_CHASSIS_WHEEL_SPEED_MAX_MPS -
        std::fmax(std::fabs(m_translation_forward_mps), std::fabs(m_translation_left_mps)));
    Math_Constrain(&in_vw, -rotation_margin, rotation_margin);
    m_rotation_ramp_wz_rad_s = in_vw / m_wheelbase;
    Chassis_Body_Output_Forward_Mps = m_translation_forward_mps;
    Chassis_Body_Output_Left_Mps = m_translation_left_mps;
    Chassis_Body_Output_Wz_Rad_S = m_rotation_ramp_wz_rad_s;
    Chassis_Rotation_Wheel_Mps = in_vw;
    LI_Wheel_Input_X_Mps = -m_translation_left_mps;
    LI_Wheel_Input_Y_Mps = m_translation_forward_mps;

    if (!m_body_control_active) {
        m_pid_forward.Reset(Chassis_Body_Feedback_Forward_Mps);
        m_pid_left.Reset(Chassis_Body_Feedback_Left_Mps);
        m_pid_rotation.Reset(Chassis_Body_Feedback_Wz_Rad_S);
        m_body_control_active = true;
    }
    m_pid_forward.Set_Target(Chassis_Body_Output_Forward_Mps);
    m_pid_forward.Set_Now(Chassis_Body_Feedback_Forward_Mps);
    m_pid_left.Set_Target(Chassis_Body_Output_Left_Mps);
    m_pid_left.Set_Now(Chassis_Body_Feedback_Left_Mps);
    m_pid_rotation.Set_Target(Chassis_Body_Output_Wz_Rad_S);
    m_pid_rotation.Set_Now(Chassis_Body_Feedback_Wz_Rad_S);
    const float integral_before[3] = {m_pid_forward.Get_Integral_Error(), m_pid_left.Get_Integral_Error(),
                                      m_pid_rotation.Get_Integral_Error()};
    // 同周期先计算PID再分配，避免中供原实现使用上一周期PID输出的额外延迟。
    m_pid_forward.TIM_Calculate_PeriodElapsedCallback();
    m_pid_left.TIM_Calculate_PeriodElapsedCallback();
    m_pid_rotation.TIM_Calculate_PeriodElapsedCallback();
    Chassis_Body_PID_Out[0] = m_pid_forward.Get_Out();
    Chassis_Body_PID_Out[1] = m_pid_left.Get_Out();
    Chassis_Body_PID_Out[2] = m_pid_rotation.Get_Out();
    float current_limits[4];
    for (unsigned i = 0; i < 4; ++i) {
        current_limits[i] = m_motors[i]->Get_Current_Max();
        if (current_limits[i] > USER_CHASSIS_WHEEL_CURRENT_MAX_A)
            current_limits[i] = USER_CHASSIS_WHEEL_CURRENT_MAX_A;
    }
    if (!Chassis_Body_Control::Allocate_Currents(Chassis_Body_PID_Out[0], Chassis_Body_PID_Out[1],
            Chassis_Body_PID_Out[2], m_radius, m_wheelbase, current_limits,
            Chassis_Wheel_Command_Current_A, Chassis_Current_Allocation_Scale)) {
        Stop_Body_Control();
        return;
    }
    // 当前Ki=0；分配饱和时回退本周期积分，避免将来启用积分后在此处继续累积。
    if (Chassis_Current_Allocation_Scale < 1.0f) {
        m_pid_forward.Set_Integral_Error(integral_before[0]);
        m_pid_left.Set_Integral_Error(integral_before[1]);
        m_pid_rotation.Set_Integral_Error(integral_before[2]);
    }
    const float motor_v[4] = {LI_Wheel_Input_X_Mps + in_vw, -LI_Wheel_Input_X_Mps + in_vw,
                              LI_Wheel_Input_Y_Mps + in_vw, -LI_Wheel_Input_Y_Mps + in_vw};
    for (unsigned i = 0; i < 4; ++i) {
        m_motors[i]->Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        m_motors[i]->Set_Feedforward_Current(0.0f);
        m_motors[i]->Set_Feedforward_Omega(0.0f);
        m_motors[i]->Set_Target_Omega(motor_v[i] * m_vel_to_omega_coeff); // 仅保留轮速目标观测。
        m_motors[i]->Set_Target_Current(Chassis_Wheel_Command_Current_A[i]);
        m_motors[i]->TIM_Calculate_PeriodElapsedCallback();
    }
}

/**
 * @brief 失能、坐标异常或轮速反馈失效时立即归零电流及控制历史。
 * @details 无参数；保留本周期有效轮速观测供大YAW补偿使用，恢复时从零规划起步。
 */
void Chassis::Stop_Body_Control()
{
    m_body_control_active = false;
    m_translation_forward_mps = m_translation_left_mps = m_rotation_ramp_wz_rad_s = 0.0f;
    m_pid_forward.Reset();
    m_pid_left.Reset();
    m_pid_rotation.Reset();
    Chassis_Body_Output_Forward_Mps = Chassis_Body_Output_Left_Mps = Chassis_Body_Output_Wz_Rad_S = 0.0f;
    Chassis_Rotation_Wheel_Mps = LI_Wheel_Input_X_Mps = LI_Wheel_Input_Y_Mps = 0.0f;
    Chassis_Current_Allocation_Scale = 0.0f;
    for (unsigned i = 0; i < 3; ++i) Chassis_Body_PID_Out[i] = 0.0f;
    for (unsigned i = 0; i < 4; ++i) {
        Chassis_Wheel_Command_Current_A[i] = 0.0f;
        m_motors[i]->Set_Control_Method(Motor_DJI_Control_Method_CURRENT);
        m_motors[i]->Set_Target_Omega(0.0f);
        m_motors[i]->Set_Target_Current(0.0f);
        m_motors[i]->Set_Feedforward_Current(0.0f);
        m_motors[i]->Set_Feedforward_Omega(0.0f);
        m_motors[i]->TIM_Calculate_PeriodElapsedCallback();
    }
}

void Chassis::TIM_100ms_Alive_PeriodElapsedCallback() {
    static bool initialed = false;
    static uint8_t cnt[4] = {0};

    for (uint8_t i = 0; i < 4; i++) {
        if (cnt[i] >= 10)
            continue;

        m_motors[i]->TIM_100ms_Alive_PeriodElapsedCallback();

        if (m_motors[i]->Get_Status() != Motor_DJI_Status_ENABLE) {
            if (!initialed)
                return;

//            cnt[i]++;
//            LOG_WARNING("电机" + std::to_string(i) + "掉线，重连中: " + std::to_string(cnt[i]));
//            if (cnt[i] >= 10)
//                LOG_ERROR("电机" + std::to_string(i) + "彻底丢失");
        } else {
            initialed = true;
            cnt[i] = 0;  // 恢复在线，重置计数
        }
    }
	
	/* [大YAW自动Enter隔离 2026-08-02]
	 * 修改：无论输出宏为何值都不调用DM底层Alive；该函数掉线时会无条件发送Enter，可能绕过板间安全状态机。
	 * 电机Enter/Exit现在只由ita_robot.cpp的大YAW控制状态机显式管理。 */
}
