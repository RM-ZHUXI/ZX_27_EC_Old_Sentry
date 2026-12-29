#pragma once
#include "board_imu_heater.h"

namespace BoardImuCalibration
{
// 2026-12-02 合并：原 fallback -0.0132598963 + 原残余补偿 +0.0096898103
// = -0.0035700860 rad/s ≈ -0.2046deg/s，统一写入基础固定零偏。
// 残余补偿清零，避免重复扣除。
constexpr float kFallbackZRadS = -0.0035700860f;

// 残余补偿已并入 kFallbackZRadS，这里保持 0。
constexpr float kResidualZOffsetRadS = 0.0f;

inline float CorrectZRate(float rate_rad_s, bool enabled)
{
    return rate_rad_s - (enabled ? kResidualZOffsetRadS : 0.0f);
}

// 启动只放行一次；固定零偏模式也必须先恒温，之后温度波动不清零姿态。
inline bool StartupReady(bool require_calibration, bool calibrated, bool temperature_ready, bool already_ready)
{
    return already_ready || (temperature_ready && (!require_calibration || calibrated));
}

enum class Phase : uint8_t { WaitTemperature, WaitStill, Sampling, Done };

// 非阻塞一次性校准。温控、SPI、姿态调度始终继续运行。
class Calibrator
{
public:
    void Reset(uint32_t samples = 200U, uint32_t hold_ms = 500U, uint32_t max_gap_ms = 10U)
    {
        *this = Calibrator{};
        target = samples;
        required_hold = hold_ms;
        max_gap = max_gap_ms;
    }

    void Interrupt()
    {
        if (done) return;
        phase = Phase::WaitTemperature;
        held_ms = count = 0U;
        consecutive = false;
        for (unsigned i = 0; i < 3; ++i) sum[i] = 0.0f;
    }

    // true 只在本次首次完成时返回；温度再次波动不自动重校准或重置姿态。
    bool Step(bool temperature_ready, bool stationary, const float raw_rad_s[3], uint32_t now)
    {
        if (done) return false;
        bool finite = true;
        for (unsigned i = 0; i < 3; ++i) finite = finite && BoardImuHeater::Finite(raw_rad_s[i]);
        if (!temperature_ready || !stationary || !finite || target == 0U)
        {
            Interrupt();
            phase = temperature_ready ? Phase::WaitStill : Phase::WaitTemperature;
            return false;
        }
        const uint32_t dt = now - previous_tick;
        if (!consecutive || dt == 0U || dt > max_gap)
        {
            Interrupt();
            consecutive = true;
            previous_tick = now;
            phase = Phase::WaitStill;
            return false;
        }
        previous_tick = now;
        held_ms = held_ms >= required_hold || dt >= required_hold - held_ms ? required_hold : held_ms + dt;
        if (held_ms < required_hold)
        {
            phase = Phase::WaitStill;
            return false;
        }
        phase = Phase::Sampling;
        for (unsigned i = 0; i < 3; ++i) sum[i] += raw_rad_s[i];
        if (++count < target) return false;
        for (unsigned i = 0; i < 3; ++i) mean[i] = sum[i] / static_cast<float>(count);
        done = true;
        phase = Phase::Done;
        return true;
    }

    Phase phase = Phase::WaitTemperature;
    uint32_t held_ms = 0U;
    uint32_t count = 0U;
    float mean[3] = {};
    bool done = false;

private:
    uint32_t target = 200U;
    uint32_t required_hold = 500U;
    uint32_t max_gap = 10U;
    uint32_t previous_tick = 0U;
    float sum[3] = {};
    bool consecutive = false;
};
}
