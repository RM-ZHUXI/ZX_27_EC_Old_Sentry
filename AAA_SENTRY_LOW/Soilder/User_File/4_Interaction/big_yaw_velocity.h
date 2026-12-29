#pragma once
#include <cmath>

// [自转世界角保持 2026-09-15] 纯计算策略，供固件与离线回归共用；角速度均为rad/s。
namespace Big_Yaw_Velocity
{
constexpr float Deg_To_Rad = 0.01745329251994329577f; // [2026-09-15] CAN世界速度deg/s转rad/s。
inline float Clamp(float value, float limit)
{
    return value < -limit ? -limit : (value > limit ? limit : value);
}
inline float Estimate_Chassis(float world_rate, float relative_rate)
{
    // 世界大YAW速度 = 底盘世界速度 + 大YAW相对底盘速度；两路必须已统一正方向。
    return world_rate - relative_rate;
}
// 底盘旋转轴->大YAW世界轴方向适配；指令和轮速估计共用，保留旧函数名。
inline float Chassis_Command_In_Yaw_Frame(float executed_body_wz) { return -executed_body_wz; }
inline float Cruise_Relative_Rate(float executed_body_wz)
{
    return -0.77f * Chassis_Command_In_Yaw_Frame(executed_body_wz);
}
/**
 * @brief 将有效底盘反馈角速度转换为补偿目标，单位rad/s。
 * @param feedback_valid 四轮反馈是否有效；无效时返回0。
 * @param chassis_rate 已转换至大YAW世界轴方向的底盘轮速估计。
 * @param gain 补偿增益，非负；limit为补偿幅值上限，单位rad/s。
 */
inline float Wheel_Feedforward_Target(bool feedback_valid, float chassis_rate,
                                     float gain, float limit)
{
    if (!feedback_valid || !std::isfinite(chassis_rate) || !std::isfinite(gain) ||
        !std::isfinite(limit) || gain < 0.0f || limit <= 0.0f)
        return 0.0f;
    const float target = chassis_rate * gain;
    return std::isfinite(target) ? Clamp(target, limit) : 0.0f;
}
// 保留旧接口供已有离线测试使用；固件补偿入口使用Wheel_Feedforward_Target。
inline float Spin_Feedforward_Target(bool spin_mode, float executed_wz,
                                     float gain, float limit)
{
    return Wheel_Feedforward_Target(spin_mode, executed_wz, gain, limit);
}
inline float Slew_Rate(float current, float target, float max_step)
{
    if (!std::isfinite(current) || !std::isfinite(target) ||
        !std::isfinite(max_step) || max_step <= 0.0f)
        return 0.0f;
    return current + Clamp(target - current, max_step);
}
/**
 * @brief 直接应用本周期轮速补偿，取消补偿独立斜坡；ACTIVE首周期或反馈失效归零。
 * @param target 一比一反馈补偿目标，rad/s；feedback_valid四轮反馈有效性。
 * @param entering_active 是否首次进入ACTIVE；true保持原无扰同步零输出。
 */
inline float Update_Wheel_Feedforward(float target, bool feedback_valid, bool entering_active)
{
    return entering_active || !feedback_valid || !std::isfinite(target) ? 0.0f : target;
}
// 本次上电首次有效的4310关节角，只保存在RAM。退出模式仅重置回位轨迹。
struct Relative_Hold
{
    bool captured = false;
    bool active = false;
    float startup_rad = 0.0f;
    float target_rad = 0.0f;
    float error_rad = 0.0f;

    void Capture(bool valid, float angle_rad)
    {
        if (!captured && valid && std::isfinite(angle_rad))
        {
            startup_rad = angle_rad;
            captured = true;
        }
    }

    static float Wrap(float angle)
    {
        constexpr float pi = 3.14159265358979323846f;
        if (angle > pi) return angle - 2.0f * pi;
        if (angle < -pi) return angle + 2.0f * pi;
        return angle;
    }

    // 1ms调度。新模式单独按关节误差纠偏，复用已有比例增益，不带入世界角积分。
    float Step(float angle_rad, float kp)
    {
        constexpr float return_rate = 60.0f * Deg_To_Rad;
        if (!active)
        {
            target_rad = angle_rad;
            active = true;
        }
        const float step = Clamp(Wrap(startup_rad - target_rad), return_rate * 0.001f);
        target_rad = Wrap(target_rad + step);
        error_rad = Wrap(target_rad - angle_rad);
        return Clamp(kp * error_rad, return_rate);
    }
};

inline float Motor_Command(float world_command, float chassis_rate, float sign, float limit)
{
    // 电机速度环执行的是关节速度，不是世界速度；补偿后再限制实际电机速度。
    return sign * Clamp(world_command - chassis_rate, limit);
}
}
