#ifndef RBT_FIRE_DELAY_H
#define RBT_FIRE_DELAY_H

#include <stdint.h>
#include <math.h>

// Observation only: never writes motor commands. All calls must be serialized.
// RPM uses the same gearbox-scaled units as Get_Now_RPM()/Shoot_Speed.
class Class_Fire_Delay
{
public:
    enum Status : uint8_t {
        IDLE = 0, WAITING = 1, DETECTED = 2, NOT_READY = 3,
        TIMEOUT = 4, CANCELLED = 5, FEEDBACK_LOST = 6
    };
    static constexpr float Threshold_RPM = 330.0f;
    static constexpr uint32_t Timeout_ms = 1000U;
    static constexpr uint32_t Feedback_Max_Age_ms = 20U;

    // Debugger-visible result. Read Delay_ms only when State == DETECTED.
    volatile uint8_t State = IDLE;
    volatile uint32_t Request_Count = 0U;
    volatile uint32_t Command_Tick_ms = 0U;
    volatile uint32_t Detect_Tick_ms = 0U;
    volatile uint32_t Delay_ms = UINT32_MAX;
    volatile uint8_t Detected_Wheel = 0U; // 0=none, 1=left, 2=right
    volatile float Detected_RPM = 0.0f;  // absolute feedback speed

    void Update(bool request, bool enabled, uint32_t now)
    {
        const bool rising = request && !last_request_;
        last_request_ = request;
        enabled_ = enabled;
        if (rising) {
            ++Request_Count;
            Command_Tick_ms = now;
            Detect_Tick_ms = 0U;
            Delay_ms = UINT32_MAX;
            Detected_Wheel = 0U;
            Detected_RPM = 0.0f;
            // A wheel already below 330 before the request is not a shot.
            State = enabled && Fresh(now) &&
                    rpm_[0] >= Threshold_RPM && rpm_[1] >= Threshold_RPM
                        ? WAITING : NOT_READY;
        }
        Check(now);
    }

    // One call per newly decoded CAN frame; wheel is 0=left, 1=right.
    void On_Feedback(uint8_t wheel, float rpm, uint32_t now)
    {
        if (wheel > 1U) return;
        rpm_[wheel] = fabsf(rpm);
        tick_[wheel] = now;
        seen_[wheel] = true;
        Check(now);
        if (State == WAITING && rpm_[wheel] < Threshold_RPM) {
            Detect_Tick_ms = now;
            Delay_ms = static_cast<uint32_t>(now - Command_Tick_ms);
            Detected_Wheel = wheel + 1U;
            Detected_RPM = rpm_[wheel];
            State = DETECTED; // publish only after the result fields are ready
        }
    }

private:
    bool last_request_ = false;
    bool enabled_ = false;
    bool seen_[2] = {false, false};
    float rpm_[2] = {0.0f, 0.0f};
    uint32_t tick_[2] = {0U, 0U};

    bool Fresh(uint32_t now) const
    {
        return seen_[0] && seen_[1] &&
            static_cast<uint32_t>(now - tick_[0]) <= Feedback_Max_Age_ms &&
            static_cast<uint32_t>(now - tick_[1]) <= Feedback_Max_Age_ms;
    }

    void Check(uint32_t now)
    {
        if (State != WAITING) return;
        if (!enabled_) State = CANCELLED;
        else if (static_cast<uint32_t>(now - Command_Tick_ms) >= Timeout_ms)
            State = TIMEOUT;
        else if (!Fresh(now)) State = FEEDBACK_LOST;
        // Request falling alone does not cancel: the physical response can lag
        // a short command pulse. Results stay latched until the next rising edge.
    }
};

#endif
