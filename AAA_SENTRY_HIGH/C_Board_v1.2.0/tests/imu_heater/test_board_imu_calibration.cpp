#include "../../User_Files/2_Module/IMU/Board_IMU/board_imu_calibration.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using BoardImuCalibration::Calibrator;
using BoardImuCalibration::Phase;

static uint32_t AdvanceToSampling(Calibrator &c, uint32_t now, const float raw[3])
{
    c.Step(true, true, raw, now);
    for (int i = 0; i < 250; ++i) c.Step(true, true, raw, now += 2U);
    assert(c.phase == Phase::Sampling && c.count == 1U && c.held_ms == 500U);
    return now;
}

int main()
{
    const float raw[3] = {0.001f, -0.002f, -0.013f};
    Calibrator c;
    uint32_t now = 0U;
    for (; now < 30000U; now += 2U) assert(!c.Step(false, true, raw, now));
    assert(c.phase == Phase::WaitTemperature && c.count == 0 && c.held_ms == 0);
    // 预热期间静止再久，也不能替代恒温后的500ms。
    now = AdvanceToSampling(c, now, raw);
    for (int i = 0; i < 50; ++i) assert(!c.Step(true, true, raw, now += 2U));
    c.Step(true, false, raw, now += 2U);
    assert(c.count == 0 && c.held_ms == 0 && c.phase == Phase::WaitStill);
    now = AdvanceToSampling(c, now + 2U, raw);
    c.Step(false, true, raw, now += 2U);
    assert(c.count == 0 && c.phase == Phase::WaitTemperature);
    now = AdvanceToSampling(c, now + 2U, raw);
    c.Step(true, true, raw, now += 12U); // 长间隔不能拼接两段采样。
    assert(c.count == 0 && c.held_ms == 0);
    c.Interrupt(); // SPI失败即使没进入Step，也要清空窗口。
    now = AdvanceToSampling(c, now + 2U, raw);
    for (int i = 0; i < 198; ++i) assert(!c.Step(true, true, raw, now += 2U));
    assert(c.count == 199 && !c.done);
    assert(c.Step(true, true, raw, now += 2U));
    assert(c.count == 200 && c.done && c.phase == Phase::Done);
    for (unsigned i = 0; i < 3; ++i) assert(std::fabs(c.mean[i] - raw[i]) < 1e-6f);
    const float saved_z = c.mean[2];
    // 运行中温度变化、运动或读数中断，不自动重校准或重复提交均值。
    c.Interrupt();
    assert(!c.Step(false, false, raw, now += 500U));
    assert(c.done && c.phase == Phase::Done && c.mean[2] == saved_z);

    c.Reset();
    now = AdvanceToSampling(c, 0xfffffe00U, raw); // 毫秒回绕。
    float bad[3] = {raw[0], raw[1], raw[2]};
    const uint32_t nan_bits = 0x7fc00000U;
    std::memcpy(&bad[2], &nan_bits, sizeof(nan_bits));
    c.Step(true, true, bad, now += 2U);
    assert(c.count == 0 && c.held_ms == 0 && !c.done);

    // 温控 + 校准串联：稳定2s后，再静止500ms，再200帧。
    BoardImuHeater::Controller heater;
    heater.Reset(0U);
    c.Reset();
    uint32_t completed_at = 0U;
    bool fixed_bias_ready = false;
    uint32_t fixed_bias_ready_at = 0U;
    for (now = 0; now <= 6000U; now += 2U)
    {
        heater.CheckTimeout(now);
        if (now >= BoardImuHeater::kStartupMs && now % BoardImuHeater::kPollMs == 0)
            heater.Sample(40.0f, true, now);
        const bool warm = heater.state == BoardImuHeater::State::Stable &&
                          heater.fault == BoardImuHeater::Fault::None;
        const bool next_fixed_ready = BoardImuCalibration::StartupReady(false, false, warm, fixed_bias_ready);
        if (next_fixed_ready && !fixed_bias_ready) fixed_bias_ready_at = now;
        fixed_bias_ready = next_fixed_ready;
        if (now < 4000U) assert(!fixed_bias_ready);
        // 自动校准模式仍不可绕过校准，固定模式不要求伪造校准完成。
        if (!c.done) assert(!BoardImuCalibration::StartupReady(true, false, warm, false));
        if (c.Step(warm, true, raw, now))
        {
            assert(completed_at == 0U);
            completed_at = now;
        }
        if (now < 4000U) assert(!c.done && c.count == 0U && c.held_ms == 0U);
    }
    assert(completed_at == 4898U);
    assert(fixed_bias_ready_at == 4000U); // 2s转换等待+2s恒温，不再增加500ms和200帧。
    assert(BoardImuCalibration::StartupReady(false, false, false, fixed_bias_ready));
    assert(!BoardImuCalibration::StartupReady(false, false, false, false));
    assert(std::fabs(c.mean[2] - raw[2]) < 1e-6f); // 新均值不叠加旧日志修正。

    const float residual_rad_s = (-7.0f / 260.0f) * 0.017453292519943295f;
    assert(std::fabs(BoardImuCalibration::kFallbackZRadS - (-0.01279f + residual_rad_s)) < 1e-8f);
    // 新的-1deg/300s残差修正只在校准后生效，方向必须是增加正向角速度。
    const float mean_before_trim = c.mean[2];
    const float drift_rate = (-1.0f / 300.0f) * 0.017453292519943295f;
    assert(BoardImuCalibration::CorrectZRate(drift_rate, false) == drift_rate);
    assert(std::fabs(BoardImuCalibration::CorrectZRate(drift_rate, true)) < 1e-10f);
    double correction_deg = 0.0;
    for (int i = 0; i < 150000; ++i)
        correction_deg += BoardImuCalibration::CorrectZRate(0.0f, true) * 0.002 * 57.29577951308232;
    assert(std::fabs(correction_deg - 1.0) < 1e-6); // 300s提供约+1deg，不随调用次数叠加偏置。
    assert(c.mean[2] == mean_before_trim); // 固定补偿未改写本次自动校准的原始均值。
    std::puts("Warm calibration tests passed (temperature gate, stillness, interruptions, mean, one-shot, wrap, bias sign).");
}
