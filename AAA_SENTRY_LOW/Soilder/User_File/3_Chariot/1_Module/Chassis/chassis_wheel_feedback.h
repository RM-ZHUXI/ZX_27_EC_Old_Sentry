#pragma once
#include <cmath>
#include <cstdint>

namespace Chassis_Wheel_Feedback
{
/**
 * @brief 判断轮速反馈是否收到且未超时，使用无符号差值兼容HAL计数回绕。
 * @param received 是否至少收到一帧；now/last分别为当前/接收时间，timeout为允许帧龄，单位ms。
 */
inline bool Feedback_Is_Fresh(bool received, uint32_t now, uint32_t last, uint32_t timeout)
{
    return received && static_cast<uint32_t>(now - last) <= timeout;
}
/**
 * @brief 按本车四轮运动学反解底盘车体坐标速度。
 * @param wheel_omega x_p/x_m/y_p/y_m的减速后轮轴速度，单位rad/s，不再除减速比。
 * @param wheel_online 对应四轮帧龄有效状态；任意未接收或超时即拒绝整组反馈。
 * @param radius 轮半径m；wheelbase为旋转半径m，均须有限且大于0。
 * @param body_forward 前向m/s；body_left左向m/s；body_wz逆时针rad/s；失败时全部清零。
 * @details 四轮轮缘速度为 -left+Rw、+left+Rw、+forward+Rw、-forward+Rw。
 *          因此forward=r*(y_p-y_m)/2，left=r*(x_m-x_p)/2，wz=r*sum/(4R)。
 *          这是轮速推算，不包含轮胎打滑造成的对地速度误差。
 */
inline bool Estimate_Body_Twist(const float wheel_omega[4], const bool wheel_online[4],
                                float radius, float wheelbase,
                                float &body_forward, float &body_left, float &body_wz)
{
    body_forward = 0.0f;
    body_left = 0.0f;
    body_wz = 0.0f;
    if (!std::isfinite(radius) || !std::isfinite(wheelbase) || radius <= 0.0f || wheelbase <= 0.0f)
        return false;
    float sum = 0.0f;
    for (unsigned i = 0; i < 4; ++i) {
        if (!wheel_online[i] || !std::isfinite(wheel_omega[i])) return false;
        sum += wheel_omega[i];
    }
    const float forward = (wheel_omega[2] - wheel_omega[3]) * (radius * 0.5f);
    const float left = (wheel_omega[1] - wheel_omega[0]) * (radius * 0.5f);
    const float wz = (sum * 0.25f) * (radius / wheelbase);
    if (!std::isfinite(forward) || !std::isfinite(left) || !std::isfinite(wz)) return false;
    body_forward = forward;
    body_left = left;
    body_wz = wz;
    return true;
}

// 保留已有只读取旋转速度的接口，供旧离线测试和其他调用使用。
inline bool Estimate_Body_Wz(const float wheel_omega[4], const bool wheel_online[4],
                             float radius, float wheelbase, float &body_wz)
{
    float forward, left;
    return Estimate_Body_Twist(wheel_omega, wheel_online, radius, wheelbase,
                               forward, left, body_wz);
}
}
