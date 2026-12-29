#pragma once
#include <cmath>

namespace Chassis_Body_Control
{
/**
 * @brief 对底盘坐标系平移目标作二维斜坡，加速和减速分别限制合成增量。
 * @param forward/left 上周期规划值，原地更新，单位m/s；target_*为本周期目标。
 * @param acceleration/deceleration 加速/减速限制，单位m/s²；dt为控制周期，单位s。
 * @return 输入均有效时返回true；无效时清零规划并返回false，由调用者失能。
 * @details 先处理各轴幅值减小或反向到零，再按加速限制建立新速度；不使用轮速反馈跳变。
 *          混合指令的减速阶段暂缓其他轴加速，防止用大减速度绕过起步限制。
 */
inline bool Step_Translation(float &forward, float &left, float target_forward,
                             float target_left, float acceleration, float deceleration, float dt)
{
    if (!std::isfinite(forward) || !std::isfinite(left) ||
        !std::isfinite(target_forward) || !std::isfinite(target_left) ||
        !std::isfinite(acceleration) || !std::isfinite(deceleration) || !std::isfinite(dt) ||
        acceleration <= 0.0f || deceleration <= 0.0f || dt <= 0.0f) {
        forward = left = 0.0f;
        return false;
    }
    // 每轴反向先到零，同向降速先到较小目标；其余轴暂时保持，随后再一起加速。
    const auto brake_goal = [](float current, float target) {
        if ((current > 0.0f && target < 0.0f) || (current < 0.0f && target > 0.0f))
            return 0.0f;
        return std::fabs(target) < std::fabs(current) ? target : current;
    };
    const float brake_forward = brake_goal(forward, target_forward);
    const float brake_left = brake_goal(left, target_left);
    const bool braking = brake_forward != forward || brake_left != left;
    const float goal_forward = braking ? brake_forward : target_forward;
    const float goal_left = braking ? brake_left : target_left;
    const float df = goal_forward - forward;
    const float dl = goal_left - left;
    const float distance = std::hypot(df, dl);
    if (!std::isfinite(distance)) {
        forward = left = 0.0f;
        return false;
    }
    const float step = (braking ? deceleration : acceleration) * dt;
    if (distance <= step) {
        forward = goal_forward;
        left = goal_left;
    } else {
        forward += df * (step / distance);
        left += dl * (step / distance);
    }
    return true;
}

/**
 * @brief 将中供形式的整车PID控制量分配为本车四轮电流，并统一比例限流。
 * @param forward/left/rotation 三路PID输出；是待几何缩放的控制量，不是实测速度。
 * @param radius 轮半径m；wheelbase旋转半径m；limits为各轮电流上限A。
 * @param currents 输出电流A，顺序为201、203、202、204；scale返回统一缩放比例。
 * @return 参数和分配结果有效时返回true；否则四轮电流归零。
 * @details 沿用中供“平移输出除r、旋转输出乘R/r”的数值定义；不再调用单轮速度PID。
 */
inline bool Allocate_Currents(float forward, float left, float rotation,
                              float radius, float wheelbase, const float limits[4],
                              float currents[4], float &scale)
{
    scale = 0.0f;
    for (unsigned i = 0; i < 4; ++i) currents[i] = 0.0f;
    if (!std::isfinite(forward) || !std::isfinite(left) || !std::isfinite(rotation) ||
        !std::isfinite(radius) || !std::isfinite(wheelbase) || radius <= 0.0f || wheelbase <= 0.0f)
        return false;
    const float spin = rotation * wheelbase;
    const float raw[4] = {(-left + spin) / radius, (left + spin) / radius,
                          (forward + spin) / radius, (-forward + spin) / radius};
    float ratio = 1.0f;
    for (unsigned i = 0; i < 4; ++i) {
        if (!std::isfinite(raw[i]) || !std::isfinite(limits[i]) || limits[i] <= 0.0f)
            return false;
        if (std::fabs(raw[i]) > limits[i]) {
            const float candidate = limits[i] / std::fabs(raw[i]);
            if (candidate < ratio) ratio = candidate;
        }
    }
    for (unsigned i = 0; i < 4; ++i) currents[i] = raw[i] * ratio;
    scale = ratio;
    return true;
}
}
