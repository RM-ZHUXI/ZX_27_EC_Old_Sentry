#pragma once
#include <cstdint>

namespace Cruise_Motion
{
/* [巡航摆动器 2026-11-26]
 * 目标角按固定速率在 [lower, upper] 之间往返；端点最后一步缩短，下一周期反向。
 * 起点已在区间外（例如巡航从抬头姿态开始、Pitch 新区间为 0~-21deg）时，
 * 先按同一速率把目标走回区间，禁止单周期直接跳到端点造成目标阶跃。 */
inline float Advance_Sweep(float target, int8_t &direction, float rate_dps,
                           float dt, float lower, float upper)
{
    const float step = rate_dps * dt;
    if (target > upper)
    {
        direction = -1;
        const float next = target - step;
        return (next <= upper) ? upper : next;
    }
    if (target < lower)
    {
        direction = 1;
        const float next = target + step;
        return (next >= lower) ? lower : next;
    }
    target += static_cast<float>(direction) * step;
    if (target >= upper) { direction = -1; return upper; }
    if (target <= lower) { direction = 1; return lower; }
    return target;
}

/* [世界等速摆动 2026-11-26]
 * 按带符号的相对速率推进；该速率由调用者按“方向*世界速率-大YAW实测世界速率”算好，
 * 因此两段可以不同速（大YAW世界慢转时，顺/逆两段相对速度必须不同）。
 * 到上下端点夹住并反向，下一周期调用者按新方向重算速率。 */
inline float Advance_Sweep_Rate(float target, int8_t &direction, float rate_dps,
                                float dt, float lower, float upper)
{
    const float next = target + rate_dps * dt;
    if (next >= upper) { direction = -1; return upper; }
    if (next <= lower) { direction = 1; return lower; }
    return next;
}
}
