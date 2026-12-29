#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

// [2026-11-04] Pure, allocation-free online profile. All angles are continuous
// world degrees; velocity is deg/s and acceleration is deg/s^2.
// A moving goal is extrapolated at goal_velocity during this one time step.
namespace Yaw_Trapezoid
{
// Release firmware uses -Ofast. Bit checks must survive -ffinite-math-only;
// std::isfinite can otherwise be optimized to true for NaN/Inf inputs.
inline bool Finite(double value)
{
    uint64_t bits;
    static_assert(sizeof(bits) == sizeof(value), "64-bit double required");
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7ff0000000000000ULL) != 0x7ff0000000000000ULL;
}
inline bool Finite(float value)
{
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}
struct State
{
    double position = 0.0;
    double velocity = 0.0;
};

struct Limits
{
    double velocity = 200.0;
    double acceleration = 200.0;
    double deceleration = 200.0;
};

inline double Clamp(double x, double lo, double hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

// Returns false without changing state for invalid inputs. The caller owns
// fault/handshake resets; normal replanning always continues the previous state.
inline bool Step(State &state, double goal_position, double goal_velocity,
                 double dt, const Limits &limits)
{
    if (!Finite(state.position) || !Finite(state.velocity) ||
        !Finite(goal_position) || !Finite(goal_velocity) ||
        !Finite(dt) || dt <= 0.0 ||
        !Finite(limits.velocity) || limits.velocity <= 0.0 ||
        !Finite(limits.acceleration) || limits.acceleration <= 0.0 ||
        !Finite(limits.deceleration) || limits.deceleration <= 0.0)
        return false;

    constexpr double eps = 1.0e-10;
    const double goal_v = Clamp(goal_velocity, -limits.velocity, limits.velocity);
    double accel = limits.acceleration;
    double decel = limits.deceleration;
    // In a translating goal frame, speeding up relative to the goal can be
    // physical braking (or vice versa). Use the stricter bound in that case.
    if (std::fabs(goal_v) > eps)
        accel = decel = accel < decel ? accel : decel;

    const double distance = goal_position - state.position;
    const double relative_v = state.velocity - goal_v;
    const double stop_distance = relative_v * std::fabs(relative_v) / (2.0 * decel);
    // Choose the direction from the stopping point, not just position error.
    // This also handles a new goal inside the current braking distance: brake
    // first, allow physically unavoidable overshoot, then return continuously.
    const double stop_error = distance - stop_distance;
    const double direction = stop_error < 0.0 ? -1.0 : 1.0;
    const double directed_goal = direction * distance;
    double v = direction * relative_v;
    double x = 0.0;
    double remaining = dt;

    auto advance = [&](double a, double duration) -> bool {
        const double t = remaining < duration ? remaining : duration;
        x += v * t + 0.5 * a * t * t;
        v += a * t;
        remaining -= t;
        return t + eps >= duration;
    };
    auto commit = [&]() {
        state.position += goal_v * dt + direction * x;
        state.velocity = goal_v + direction * v;
    };

    if (v < -eps)
    {
        if (!advance(decel, -v / decel)) { commit(); return true; }
        v = 0.0;
    }

    const double relative_cap = limits.velocity - direction * goal_v;
    if (relative_cap <= eps)
    {
        // The moving goal already consumes all velocity authority. Match its
        // speed after braking; do not divide by zero or invent extra authority.
        commit();
        return true;
    }

    const double d = directed_goal - x;
    double peak_squared = (2.0 * accel * decel * d + decel * v * v) /
                          (accel + decel);
    if (peak_squared < 0.0) peak_squared = 0.0;
    double peak = std::sqrt(peak_squared);
    if (peak > relative_cap) peak = relative_cap;
    // Normal states are within the speed limit. If limits are reduced while
    // moving, decelerate rather than instantly clipping the existing velocity.
    if (v > peak + eps)
    {
        if (!advance(-decel, (v - peak) / decel)) { commit(); return true; }
        v = peak;
        advance(0.0, remaining);
        commit();
        return true;
    }

    double cruise_distance = d - (peak * peak - v * v) / (2.0 * accel) -
                                peak * peak / (2.0 * decel);
    if (cruise_distance < 0.0) cruise_distance = 0.0;
    if (!advance(accel, (peak - v) / accel)) { commit(); return true; }
    v = peak;
    if (peak > eps && !advance(0.0, cruise_distance / peak))
    { commit(); return true; }
    if (!advance(-decel, peak / decel)) { commit(); return true; }

    // All phases have physically completed within dt. Follow the moving goal
    // for the rest of dt, with exactly its terminal velocity.
    x = directed_goal;
    v = 0.0;
    commit();
    return true;
}
} // namespace Yaw_Trapezoid
