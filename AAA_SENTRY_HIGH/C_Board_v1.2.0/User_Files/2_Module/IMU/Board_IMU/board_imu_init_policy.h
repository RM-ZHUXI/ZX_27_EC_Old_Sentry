#pragma once
#include <cmath>
#include <cstdint>

// [Pitch启动等待修复 2026-09-15] 只判定重力初始化的资格，不把运动中的陀螺读数学习为零偏。
inline bool Board_Imu_Init_Sample_Valid(const float accel[3], const float gyro[3],
                                      float norm_tolerance_g, float max_rate_rad_s)
{
    float norm2 = 0.0f;
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!std::isfinite(accel[i]) || !std::isfinite(gyro[i]) ||
            std::fabs(gyro[i]) > max_rate_rad_s) return false;
        norm2 += accel[i] * accel[i];
    }
    return std::fabs(std::sqrt(norm2) - 1.0f) <= norm_tolerance_g;
}

inline uint32_t Board_Imu_Init_Hold(uint32_t held_ms, bool valid, uint32_t step_ms,
                                  uint32_t required_ms, uint32_t max_gap_ms)
{
    // 无效样本/调度长间隔清零；不是“超时无条件放行”，必须连续收到有效样本。
    if (!valid || step_ms == 0U || step_ms > max_gap_ms) return 0U;
    return held_ms >= required_ms || step_ms >= required_ms - held_ms ?
        required_ms : held_ms + step_ms;
}
