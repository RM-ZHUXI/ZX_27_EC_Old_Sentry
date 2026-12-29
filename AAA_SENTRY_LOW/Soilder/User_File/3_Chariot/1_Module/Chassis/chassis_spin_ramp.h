#pragma once
#include <cmath>

namespace Chassis_Spin_Ramp
{
/**
 * @brief 平滑底盘旋转指令；安全停车/导航旁路时直接采用目标，不延迟停车。
 * @param current 上周期规划角速度；target本周期死区处理后的角速度，单位rad/s。
 * @param enabled 是否启用小陀螺启动/手动退出斜坡。
 * @param accel 加速限制；decel减速限制，单位rad/s²；dt为控制周期秒数。
 * @details 反向时先减速至零，避免一次跨零沿用加速参数。无效输入输出零。
 */
inline float Step(float current, float target, bool enabled, float accel, float decel, float dt)
{
    if (!std::isfinite(target)) return 0.0f;
    if (!enabled) return target;
    if (!std::isfinite(current)) current = 0.0f;
    if (!std::isfinite(accel) || !std::isfinite(decel) || !std::isfinite(dt) ||
        accel <= 0.0f || decel <= 0.0f || dt <= 0.0f) return 0.0f;
    const bool reversing = (current > 0.0f && target < 0.0f) || (current < 0.0f && target > 0.0f);
    const float goal = reversing ? 0.0f : target;
    const float step = (std::fabs(goal) > std::fabs(current) ? accel : decel) * dt;
    const float delta = goal - current;
    return current + (delta > step ? step : (delta < -step ? -step : delta));
}
}
