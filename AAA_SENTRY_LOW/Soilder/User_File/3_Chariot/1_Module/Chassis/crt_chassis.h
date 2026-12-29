#ifndef CRT_CHASSIS_H
#define CRT_CHASSIS_H

#include "chassis_wheel_feedback.h"

#include "1_Middleware/1_Driver/CAN/drv_can.h"
#include "1_Middleware/3_Debug/debug_log.h"
#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"
#include "2_Device/IMU/dm_imu.h"
#include "2_Device/IMU_Board/IMU_board.h"
#include "2_Device/BMI088/imu.h"
#include "2_Device/Motor/Motor_DM/dvc_motor_dm.h"

#include "arm_math.h"  // 引入 ARM DSP 库

// [2026-11-22] 用CAN反馈帧龄判断轮速有效性，不依赖未调度的电机Alive回调。
#define USER_CHASSIS_WHEEL_FEEDBACK_TIMEOUT_MS        50U

// [2026-12-13] 中供整车P/I/D基准；输出按平移/r、旋转*R/r分配为电流，不是物理加速度。
#define USER_CHASSIS_BODY_KP                         (0.37f)
#define USER_CHASSIS_BODY_KI                         (0.0f)
#define USER_CHASSIS_BODY_KD                         (0.0f)
#define USER_CHASSIS_BODY_KF                         (0.0f)
#define USER_CHASSIS_BODY_TRANSLATION_OUT_MAX        (4.0f)
#define USER_CHASSIS_BODY_ROTATION_OUT_MAX           (10.0f)
#define USER_CHASSIS_TRANSLATION_ACCEL_MPS2          (3.7f)
#define USER_CHASSIS_TRANSLATION_DECEL_MPS2          (3.7f)
#define USER_CHASSIS_CONTROL_DT_S                    (0.001f)
#define USER_CHASSIS_WHEEL_SPEED_MAX_MPS             (5.0f)
#define USER_CHASSIS_WHEEL_CURRENT_MAX_A             (20.0f)
static_assert(USER_CHASSIS_TRANSLATION_ACCEL_MPS2 > 0.0f &&
              USER_CHASSIS_TRANSLATION_DECEL_MPS2 > 0.0f && USER_CHASSIS_CONTROL_DT_S > 0.0f,
              "Translation ramp requires positive acceleration, deceleration and period");

/* [2026-11-22 小陀螺底盘斜坡]
 * 转速保持1.5rad/s；启动及正常切回手动时按中供车的π rad/s²加减速。
 * 待机、断链、导航等待和坐标无效立即清零；导航自身指令不附加此斜坡。 */
#define USER_CHASSIS_SPIN_ACCEL_RAD_S2                (3.14159265358979323846f)
#define USER_CHASSIS_SPIN_DECEL_RAD_S2                (3.14159265358979323846f)
static_assert(USER_CHASSIS_SPIN_ACCEL_RAD_S2 > 0.0f && USER_CHASSIS_SPIN_DECEL_RAD_S2 > 0.0f,
              "Chassis spin ramp rates must be positive");
#define USER_CHASSIS_SPIN_CCW_WZ_RAD_S                  (3.7f) // 小陀螺/巡航共用，单位rad/s。
static_assert(USER_CHASSIS_SPIN_CCW_WZ_RAD_S > 0.0f &&
              USER_CHASSIS_SPIN_CCW_WZ_RAD_S <= 7.0f,
              "CCW chassis spin must be positive and within 7 rad/s");

/* [大YAW低速闭环安全配置 2026-08-02]
 * 修改：开放大YAW电机输出总开关，但实际输出仍受0x312/0x313/0x315、待机、电机反馈和状态机多重运行时门控。 */
#define USER_BIG_YAW_ENABLE_MOTOR_OUTPUT        1

/* [双YAW安全基线 2026-08-01]
 * 新增：开机保存电机零点默认关闭。方案A使用首帧反馈同步目标，不在每次上电改写电机零点。 */
#define USER_BIG_YAW_ENABLE_SAVE_ZERO_ON_BOOT   0

/* [大YAW实机方向修正 2026-08-03]
 * 修复：实测已出现连续15ms“世界速度命令与IMU角速度异号”，证明当前4310最终输出方向相反；
 * 仅在最终电机输出层改为-1，不修改IMU、世界目标或双YAW坐标解算符号。 */
#define USER_BIG_YAW_MOTOR_OUTPUT_SIGN (-1.0f)

/* [大YAW相对底盘坐标 2026-09-07]*/
#define USER_BIG_YAW_RELATIVE_ENCODER_SIGN             (-1.0f)
#define USER_BIG_YAW_CHASSIS_FORWARD_MOTOR_ANGLE_RAD   (0.37f)

/* [2026-11-04 大YAW速度上限] 与上板371deg/s轨迹同步；世界速度和最终关节速度
 * 均为371*pi/180 rad/s，避免任一旧3.7rad/s限幅截断轨迹前馈。 */
#define USER_BIG_YAW_MAX_WORLD_OMEGA_RAD_S             (371.0f * 0.017453292519943295f)
// 自转补偿后仍执行独立关节限幅；371deg/s权限由世界运动和底盘补偿共同使用。
// crt_chassis.h:50
#define USER_BIG_YAW_MAX_MOTOR_OMEGA_RAD_S  ((371.0f + 212.0f) * 0.017453292519943295f)  // = 583 dps
/* [2026-11-04] 世界角轨迹的误差纠偏，输出rad/s；不是达妙内部速度环。 */

#define USER_BIG_YAW_WORLD_ANGLE_KP                    (0.7f)
#define USER_BIG_YAW_WORLD_ANGLE_KI                    (0.21f)
#define USER_BIG_YAW_WORLD_ANGLE_KD                    (0.01f)
/* [底盘轮速反馈补偿 2026-11-22]
 * HOLD/FOLLOW 使用四轮反馈估算的底盘转速，停车滑行和非小陀螺旋转同样补偿。
 * 先沿用既有底盘到YAW方向换算，再从世界速度中扣除；增益0关闭补偿。
 * [2026-11-22] 一比一直接跟随有效轮速反馈，不对补偿再做变化率限制。
 * 四轮反馈失效时立即清零补偿，不回退到指令；CRUISE仍保留0.73扫描规则。 */
#define USER_BIG_YAW_SPIN_FEEDFORWARD_GAIN             (1.0f)
static_assert(USER_BIG_YAW_SPIN_FEEDFORWARD_GAIN >= 0.0f &&
              USER_BIG_YAW_SPIN_FEEDFORWARD_GAIN <= 3.0f,
              "Spin feedforward gain must be within [0, 3]");
#define USER_BIG_YAW_CHASSIS_RATE_FILTER_TAU_S          (0.030f) // 底盘转速估计低通时间常数，30ms。
#define USER_BIG_YAW_RATE_PAIR_MAX_SKEW_MS               10 // IMU/编码器接收时差上限，ms。
#define USER_BIG_YAW_MAX_TARGET_ERROR_DEG              (90.0f)  // 超过此世界角误差拒绝命令并失能。
#define USER_BIG_YAW_ZERO_HOLD_MS                      100U     // 电机使能后以0速度保持的无扰等待时间。
#define USER_BIG_YAW_ENTER_TIMEOUT_MS                  500U     // Enter后未看到使能反馈的超时。
#define USER_BIG_YAW_DIRECTION_CHECK_MIN_CMD_RAD_S     (0.05f)  // 方向检测所需最小世界速度命令。
#define USER_BIG_YAW_DIRECTION_CHECK_MIN_RATE_DPS      (2.0f)   // 方向检测所需最小IMU实测角速度。
#define USER_BIG_YAW_DIRECTION_MISMATCH_LIMIT_MS       15U      // 连续反向达到该时间立即锁存故障并Exit。

extern Class_Motor_DJI_C620 motor_x_p;
extern Class_Motor_DJI_C620 motor_x_m;
extern Class_Motor_DJI_C620 motor_y_p;
extern Class_Motor_DJI_C620 motor_y_m;
extern Class_Motor_DM_Normal motor_yaw;

class WorldPosition {
   public:
    struct Config {
        float32_t ppr;
        float32_t ratio;
        float32_t wheel_radius;
        float32_t wheelbase;
    };

    void init(const int32_t* x_p, const int32_t* x_m, const int32_t* y_p, const int32_t* y_m, Config cfg);

    void reset_origin();
    void update();

    // --- 数据获取接口 ---
    inline float32_t getAngle() const { return m_now_angle; }
    inline float32_t getXCorrection() const { return m_x_correction_m; }
    inline float32_t getYCorrection() const { return m_y_correction_m; }
    void getRawTicks(int32_t ticks[4]) const {
        ticks[0] = *m_x_p_ptr;
        ticks[1] = *m_x_m_ptr;
        ticks[2] = *m_y_p_ptr;
        ticks[3] = *m_y_m_ptr;
    }

   private:
    const int32_t *m_x_p_ptr, *m_x_m_ptr, *m_y_p_ptr, *m_y_m_ptr;
    Config m_cfg;
    float32_t m_tick_to_dist;
    float32_t m_last_shared_rot_m;
    float32_t m_x_correction_m;
    float32_t m_y_correction_m;
    float32_t m_now_angle;

    enum SlipStatus { NO_SLIP = 0, X_SLIPPING, Y_SLIPPING } m_slip_state = NO_SLIP;
};

class Chassis {
   public:
	   
    // ========== 新增 ==========
    float32_t m_gimbal_yaw_rad = 0.0f;        // 云台Yaw（弧度）
    float32_t m_gimbal_yaw_total_rad = 0.0f;  // 云台累计Yaw（弧度）
    uint8_t  m_robot_status = 0;              // 上板机器人状态
	  /* [大YAW控制权迁移 2026-08-02]
	   * 修改：保留旧字段仅供兼容观察；正式大YAW闭环由ita_robot.cpp板间安全控制器独占，不再使用0x310姿态。 */
	  bool m_yaw_ref_ready = false;

    /* [大YAW前向底盘控制监测量 2026-09-07]
     * 新增：全部可直接加入CLion实时监测，用于核对相对角、输入坐标、旋转结果和反馈失效保护。 */
    float32_t Big_Yaw_Relative_Angle_Rad = 0.0f;       // 大YAW正前方相对底盘正前方的夹角，逆时针为正，rad。
    float32_t Big_Yaw_Relative_Rate_Rad_S = 0.0f;      // 上述相对角速度，逆时针为正，rad/s。
    bool Big_Yaw_Frame_Feedback_Valid = false;         // 大YAW 0x31反馈新鲜且换算数值有限。
    bool Big_Yaw_Frame_Transform_Active = false;       // 本周期已实际执行大YAW坐标到车体坐标旋转。
    bool Big_Yaw_Frame_Transform_Blocked = false;      // 请求大YAW坐标控制但相对角反馈无效，本周期停车。
    float32_t Big_Yaw_Frame_Input_Forward_Mps = 0.0f;  // 旋转前：沿大YAW正前方的目标速度，m/s。
    float32_t Big_Yaw_Frame_Input_Left_Mps = 0.0f;     // 旋转前：沿大YAW左方向的目标速度，m/s。
    float32_t Big_Yaw_Frame_Input_Wz_Rad_S = 0.0f;     // 旋转前：底盘逆时针目标角速度，rad/s。
    float32_t Chassis_Body_Output_Forward_Mps = 0.0f;  // 坐标变换及轮速限幅后：底盘自身前向目标，m/s。
    float32_t Chassis_Body_Output_Left_Mps = 0.0f;     // 坐标变换及轮速限幅后：底盘自身左向目标，m/s。
    // [2026-11-02] Deadzone/frame gating and common wheel-speed scaling applied; rad/s.
    float32_t Chassis_Body_Output_Wz_Rad_S = 0.0f;
    // 四轮反馈反解得到的车体前向/左向速度和旋转速度；均为轮速估计，不是对地实测。
    float32_t Chassis_Body_Feedback_Forward_Mps = 0.0f;
    float32_t Chassis_Body_Feedback_Left_Mps = 0.0f;
    float32_t Chassis_Body_Feedback_Wz_Rad_S = 0.0f;
    bool Chassis_Wheel_Feedback_Valid = false; // 四轮反馈均在50ms内且数值、几何参数有效。
    float Chassis_Body_PID_Out[3] = {0.0f, 0.0f, 0.0f}; // 前/左/旋转PID控制量。
    float Chassis_Wheel_Command_Current_A[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // 限流后的201/203/202/204指令。
    float Chassis_Current_Allocation_Scale = 0.0f; // 四轮共同限流比例，失能为0。
    float32_t Chassis_Rotation_Wheel_Mps = 0.0f;       // wz乘旋转半径后的轮缘速度分量，m/s。
    /* [LI底盘轴适配修复 2026-09-08]
     * 新增：分开观察前/左语义和旧LI轮组X/Y输入，避免把TAN的前向X直接送给LI横向X轮组。 */
    float32_t LI_Wheel_Input_X_Mps = 0.0f;            // 旧LI横向X轮组平移输入，m/s；大YAW模式下等于-车体左向。
    float32_t LI_Wheel_Input_Y_Mps = 0.0f;            // 旧LI前后Y轮组平移输入，m/s；大YAW模式下等于车体前向。

    inline float32_t Get_Gimbal_Yaw_Rad() const { return m_gimbal_yaw_rad; }
    inline float32_t Get_Gimbal_Yaw_Total_Rad() const { return m_gimbal_yaw_total_rad; }
    inline uint8_t Get_Robot_Status() const { return m_robot_status; }
   
    // =========================
   
    // --- 控制目标获取 (Getters) ---
    inline float32_t Get_Target_VX() const { return m_target_vx; }
    inline float32_t Get_Target_VY() const { return m_target_vy; }
    inline float32_t Get_Target_VW() const { return m_target_vw; }
    inline bool Get_World_Frame_Status() const { return m_is_world_frame; }
    inline float32_t Get_Delay_Comp_Ms() const { return m_delay_comp_ms; }
    inline float32_t Get_Deadzone() const { return m_deadzone; }
    inline float32_t Get_IMU_Paw() const {return m_IMU.Get_IMU_Data().Yaw; }
	inline float32_t Get_Chassis_Angle() const {return m_now_angle;}

    // --- 控制目标设置 (Setters) ---
    // 仲裁后仅小陀螺/手动退出开启；安全停车或导航时旁路斜坡。
    inline void Set_Rotation_Ramp_Enabled(bool enabled) { m_rotation_ramp_enabled = enabled; }
    /** @brief 设置整车控制许可；仅合法RC/小陀螺/导航源允许输出，失能不走缓停。 */
    inline void Set_Control_Enabled(bool enabled) { m_control_enabled = enabled; }
    inline void Set_Target_VX(float32_t v_x) { m_target_vx = v_x; }
    inline void Set_Target_VY(float32_t v_y) { m_target_vy = v_y; }
    inline void Set_Target_VW(float32_t v_w) { m_target_vw = v_w; }
    inline void Set_World_Frame_Status(bool status) { m_is_world_frame = status; }
    inline void Set_Delay_Comp_Ms(float32_t ms) { m_delay_comp_ms = ms; }
    inline void Set_Deadzone(float32_t dz) { m_deadzone = dz; }

    /* [大YAW前向坐标接口 2026-09-07]
     * 新增：调用方传入所选参考系的前/左速度和底盘角速度（遥控=枪口，导航=大YAW）；内部再换算为原运动学所需的轮缘旋转速度。 */
    inline void Set_Big_Yaw_Frame_Target(float32_t forward_mps,
                                         float32_t left_mps,
                                         float32_t wz_rad_s) {
        Big_Yaw_Frame_Input_Forward_Mps = forward_mps;
        Big_Yaw_Frame_Input_Left_Mps = left_mps;
        Big_Yaw_Frame_Input_Wz_Rad_S = wz_rad_s;
        m_target_vx = forward_mps;
        m_target_vy = left_mps;
        m_target_vw = wz_rad_s * m_wheelbase;
        m_is_world_frame = true;
    }

    // Selected reference relative to chassis: RC/SPIN=muzzle; navigation=big YAW.
    // Caller selects matching angle/rate in the same cycle; existing validity handling is retained.
    inline void Set_Big_Yaw_Frame_Feedback(float32_t relative_angle_rad,
                                           float32_t relative_rate_rad_s,
                                           bool valid) {
        Big_Yaw_Relative_Angle_Rad = relative_angle_rad;
        Big_Yaw_Relative_Rate_Rad_S = relative_rate_rad_s;
        Big_Yaw_Frame_Feedback_Valid = valid;
    }

    /**
     * @brief 报错补全：一次性设置所有控制目标
     */
    void Set_Control_Target(float32_t v_x, float32_t v_y, float32_t v_w, bool is_world_frame) {
        m_target_vx = v_x;
        m_target_vy = v_y;
        m_target_vw = v_w;
        m_is_world_frame = is_world_frame;
    }

    /**
     * @brief 底盘初始化
     */
    void chassis_init(Class_Motor_DJI_C620& x_p,
                      Class_Motor_DJI_C620& x_m,
                      Class_Motor_DJI_C620& y_p,
                      Class_Motor_DJI_C620& y_m,
					  Class_Motor_DM_Normal& yaw,
                      WorldPosition::Config* cfg_in = nullptr);

    /**
     * @brief 控制主循环 (1ms)
     */
    // index依次为x_p/x_m/y_p/y_m；tick为完整8字节反馈到达时的HAL毫秒时间。
    void Notify_Wheel_Feedback(uint8_t index, uint32_t tick);
    // 遥测按单轮判断反馈时效，避免某一轮掉线时丢失其他轮的数据。
    bool Wheel_Feedback_Fresh(uint8_t index, uint32_t now) const {
        return index < 4U && Chassis_Wheel_Feedback::Feedback_Is_Fresh(
            (m_wheel_feedback_seen & (1U << index)) != 0U, now,
            m_wheel_feedback_tick[index], USER_CHASSIS_WHEEL_FEEDBACK_TIMEOUT_MS);
    }
    void TIM_1ms_Calculate_PeriodElapsedCallback();

    /**
     * @brief 健康检查循环 (100ms)
     */
    void TIM_100ms_Alive_PeriodElapsedCallback();

    // 定位实例暴露给外部
    WorldPosition m_worldPosition;

    Class_IMU m_IMU;
	Class_Board_IMU m_IMU_Board;

   private:
    /** @brief 清空规划与PID历史并向四个驱动电机写零电流；不改变轮速反馈。 */
    void Stop_Body_Control();
    Class_PID m_pid_forward;
    Class_PID m_pid_left;
    Class_PID m_pid_rotation;
    bool m_control_enabled = false;
    bool m_body_control_active = false;
    float m_translation_forward_mps = 0.0f;
    float m_translation_left_mps = 0.0f;
	   // 内部电机指针关联数组 (0:X+, 1:X-, 2:Y+, 3:Y-)
    Class_Motor_DJI_C620* m_motors[4];
    volatile uint32_t m_wheel_feedback_tick[4] = {0U, 0U, 0U, 0U};
    volatile uint8_t m_wheel_feedback_seen = 0U;
	Class_Motor_DM_Normal* m_yaw;

    // 控制状态量 (统一使用 float32_t)
    float32_t m_target_vx = 0.0f;
    float32_t m_target_vy = 0.0f;
    float32_t m_target_vw = 0.0f;
    bool m_rotation_ramp_enabled = false;
    float32_t m_rotation_ramp_wz_rad_s = 0.0f;
    float32_t m_deadzone = 0.02f;
	float32_t m_now_angle = 0.00f;
	float32_t m_target_yaw = 0.0f;
    bool m_is_world_frame = false;

    // 预计算物理系数
    float32_t m_radius;
    float32_t m_wheelbase = 0.25f;
    float32_t m_gear_ratio;
    float32_t m_vel_to_omega_coeff;

    // 系统延迟补偿参数
    float32_t m_delay_comp_ms = 1.6f;
};

#endif
