#include "../../User_Files/2_Module/IMU/Board_IMU/board_imu_heater.h"
#include <cassert>
#include <cstdio>

using namespace BoardImuHeater;

static float FromBits(uint32_t bits)
{
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

int main()
{
    float t = 0.0f;
    assert(DecodeTemperature(0x11, 0x00, t) && t == 40.0f);
    assert(DecodeTemperature(0x20, 0xa0, t) && t == 55.625f);
    assert(DecodeTemperature(0xc1, 0x00, t) && t == -40.0f);
    assert(DecodeTemperature(0x3e, 0x00, t) && t == 85.0f);
    assert(!DecodeTemperature(0x80, 0x00, t));

    Controller c;
    c.Reset(0);
    c.CheckTimeout(kStartupMs);
    assert(c.duty == 0.0f && c.state == State::Waiting);
    c.Sample(20.0f, true, kStartupMs);
    assert(c.duty == kMaxDuty && c.state == State::Warming);
    uint32_t now = kStartupMs;
    for (int i = 0; i < 1000; ++i)
    {
        now += kPollMs;
        c.Sample(20.0f, true, now);
    }
    assert(c.integral == 0.0f); // 长时间预热不积累积分。
    now += kPollMs;
    c.Sample(36.0f, true, now);
    assert(c.integral > 0.0f); // 不得因离目标超过3℃而禁止积分，防止低温稳态卡死。
    for (int i = 0; i < 500; ++i)
    {
        now += kPollMs;
        c.Sample(39.0f, true, now);
        assert(c.duty >= 0.0f && c.duty <= kMaxDuty);
    }
    assert(c.integral > 0.1f && c.integral <= kMaxDuty);
    now += kPollMs;
    c.Sample(41.0f, true, now);
    assert(c.duty == 0.0f && c.fault == Fault::None);
    now += kPollMs;
    c.Sample(39.0f, true, now);
    assert(c.duty > 0.0f); // 正常暂停后可恢复。

    c.Reset(0);
    now = kStartupMs;
    c.Sample(40.0f, true, now);
    for (uint32_t i = 0; i < kStableHoldMs / kPollMs; ++i)
    {
        now += kPollMs;
        c.Sample(40.0f, true, now);
    }
    assert(c.state == State::Stable); // 温度数值不变不等于采样失效。
    c.Sample(40.625f, true, now += kPollMs);
    assert(c.state != State::Stable && c.stable_ms == 0);
    c.Sample(40.0f, true, now += kPollMs);
    assert(c.stable_ms == 0);
    c.CheckTimeout(now + kSampleTimeoutMs);
    assert(c.fault == Fault::None);
    c.CheckTimeout(now + kSampleTimeoutMs + 1U);
    assert(c.fault == Fault::Timeout && c.duty == 0.0f);
    c.Sample(20.0f, true, now + kSampleTimeoutMs + 2U);
    assert(c.fault == Fault::Timeout && c.duty == 0.0f);

    c.Reset(0);
    c.CheckTimeout(kStartupMs + kSampleTimeoutMs + 1U);
    assert(c.fault == Fault::Timeout); // 启动后从未取得温度。
    c.Reset(0);
    c.Sample(45.0f, true, kStartupMs);
    assert(c.fault == Fault::Overheat && c.duty == 0.0f);
    c.Sample(20.0f, true, kStartupMs + kPollMs);
    assert(c.fault == Fault::Overheat && c.duty == 0.0f);

    const float bad_values[] = {FromBits(0x7fc00000U), FromBits(0x7f800000U),
                                FromBits(0xff800000U), -40.125f, 85.125f};
    for (float value : bad_values)
    {
        c.Reset(0);
        c.Sample(value, true, kStartupMs);
        assert(c.fault == Fault::Sensor && c.duty == 0.0f);
    }
    c.Reset(0);
    c.Sample(23.0f, false, kStartupMs);
    assert(c.fault == Fault::Sensor && c.duty == 0.0f); // ID 错误/总线失败。
    c.Reset(0);
    c.Trip(Fault::Pwm);
    c.Sample(20.0f, true, kStartupMs);
    assert(c.fault == Fault::Pwm && c.duty == 0.0f);

    // 32位毫秒计数回绕后，间隔和断流检查仍有效。
    c.Reset(0xfffff700U);
    now = 0xfffff700U + kStartupMs;
    c.Sample(39.0f, true, now);
    for (int i = 0; i < 20; ++i) c.Sample(39.0f, true, now += kPollMs);
    assert(c.fault == Fault::None && c.duty > 0.0f);
    c.CheckTimeout(now + kSampleTimeoutMs + 1U);
    assert(c.fault == Fault::Timeout);

    std::puts("IMU heater tests passed (decode, PI limits, stable state, faults, timeout, wraparound).");
}
