#pragma once
#include <cmath>

namespace Gimbal_Yaw_Policy
{
// [惯性越界连续控制 2026-10-31] 已同步运行的实测反馈容许4度超调至±77度；目标限位为±73度。
constexpr float Running_Overshoot_Margin_Deg = 4.0f;
inline bool Can_Track(float feedback, float target_min, float target_max, bool synchronized)
{
    const float margin = synchronized ? Running_Overshoot_Margin_Deg : 0.0f;
    return std::isfinite(feedback) && feedback >= target_min - margin && feedback <= target_max + margin;
}
}
