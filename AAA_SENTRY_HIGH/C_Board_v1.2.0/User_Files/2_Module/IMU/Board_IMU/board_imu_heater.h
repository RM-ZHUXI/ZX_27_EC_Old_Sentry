#ifndef BOARD_IMU_HEATER_H
#define BOARD_IMU_HEATER_H

#include <cstdint>
#include <cstring>

// C板 TIM10_CH1/PF6，高电平加热；占空比统一使用 0..1，转换 CCR 前再限幅。
// 初始 PI 参数需根据实板温升曲线确认，Ki 单位是占空比/(摄氏度*秒)。
namespace BoardImuHeater
{
constexpr float kTargetC = 40.0f;
constexpr float kKp = 0.15f;
constexpr float kKi = 0.005f;
constexpr float kMaxDuty = 1.0f;
constexpr float kWarmupErrorC = 3.0f; // 仅用于标记升温状态，不限制积分可用温区。
constexpr float kSoftStopC = 41.0f;  // 正常超调时暂时停热，保留降温后的调节能力。
constexpr float kOverheatC = 45.0f;  // 故障锁存，重新 Init/重启才恢复。
constexpr float kStableBandC = 0.5f;
constexpr uint32_t kStableHoldMs = 2000U;
constexpr uint32_t kPollMs = 100U;
constexpr uint32_t kStartupMs = 2000U; // BMI088 温度转换约 1.28s，先等待有效转换。
constexpr uint32_t kSampleTimeoutMs = 500U; // 成功读取的时效，不要求温度数值发生变化。
static_assert(kMaxDuty >= 0.0f && kMaxDuty <= 1.0f, "Heater duty must be in [0, 1]");
static_assert(kTargetC < kSoftStopC && kSoftStopC < kOverheatC, "Invalid heater temperature limits");

enum class State : uint8_t { Waiting = 0, Warming = 1, Regulating = 2, Stable = 3, Fault = 4 };
enum class Fault : uint8_t { None = 0, Sensor = 1, Timeout = 2, Overheat = 3, Pwm = 4 };

inline bool Finite(float value)
{
    // Release 使用 -Ofast，不能依赖可能被优化掉的 std::isfinite。
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}

inline bool DecodeTemperature(uint8_t msb, uint8_t lsb, float &temperature)
{
    if (msb == 0x80U) return false; // Bosch 定义的无效温度。
    int16_t raw = static_cast<int16_t>((static_cast<uint16_t>(msb) << 3U) | (lsb >> 5U));
    if (raw > 1023) raw -= 2048;
    temperature = static_cast<float>(raw) * 0.125f + 23.0f;
    return temperature >= -40.0f && temperature <= 85.0f;
}

inline float Clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

class Controller
{
public:
    void Reset(uint32_t now)
    {
        *this = Controller{};
        start_tick = now;
    }

    void Trip(Fault reason)
    {
        if (fault == Fault::None) fault = reason;
        state = State::Fault;
        duty = integral = 0.0f;
        stable_ms = 0U;
    }

    void CheckTimeout(uint32_t now)
    {
        if (fault != Fault::None) return;
        if ((has_sample && now - sample_tick > kSampleTimeoutMs) ||
            (!has_sample && now - start_tick > kStartupMs + kSampleTimeoutMs))
            Trip(Fault::Timeout);
    }

    void Sample(float temperature, bool valid, uint32_t now)
    {
        // 超时后新样本也不能掩盖曾经发生的断流。
        CheckTimeout(now);
        if (fault != Fault::None) return;
        if (!valid || !Finite(temperature) || temperature < -40.0f || temperature > 85.0f)
        {
            Trip(Fault::Sensor);
            return;
        }
        if (temperature >= kOverheatC)
        {
            Trip(Fault::Overheat);
            return;
        }
        const uint32_t dt_ms = has_sample ? now - sample_tick : 0U;
        sample_tick = now;
        has_sample = true;
        error = kTargetC - temperature;
        const float p = kKp * error;
        // 条件积分抗饱和：满功率且仍需升温时不继续积分，反向误差允许退出饱和。
        // 不设置固定的积分启用温区，避免散热较强时永远卡在该温区以下。
        const float candidate = Clamp(integral + kKi * error * (dt_ms * 0.001f), 0.0f, kMaxDuty);
        const float total = p + candidate;
        if ((total >= 0.0f && total <= kMaxDuty) ||
            (total > kMaxDuty && error < 0.0f) || (total < 0.0f && error > 0.0f))
            integral = candidate;
        duty = temperature >= kSoftStopC ? 0.0f : Clamp(p + integral, 0.0f, kMaxDuty);
        if (error >= -kStableBandC && error <= kStableBandC)
        {
            // 第一帧进入温区不追溯计算上一帧在温区外的时间。
            if (in_band) stable_ms = stable_ms + dt_ms < kStableHoldMs ? stable_ms + dt_ms : kStableHoldMs;
            in_band = true;
        }
        else
        {
            stable_ms = 0U;
            in_band = false;
        }
        state = stable_ms >= kStableHoldMs ? State::Stable :
                (error > kWarmupErrorC ? State::Warming : State::Regulating);
    }

    State state = State::Waiting;
    Fault fault = Fault::None;
    float duty = 0.0f;
    float integral = 0.0f;
    float error = 0.0f;
    uint32_t sample_tick = 0U;
    uint32_t stable_ms = 0U;
    bool has_sample = false;

private:
    uint32_t start_tick = 0U;
    bool in_band = false;
};
} // namespace BoardImuHeater
#endif
