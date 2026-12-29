#include "alg_linear_sta.h"

#include <cmath>

bool Class_Linear_STA::Init(const LinearSTAConfig &config)
{
    Reset();
    configured_ = false;
    const float values[] = {config.lambda, config.k1, config.k2, config.boundary,
        config.compensation_limit, config.correction_limit, config.output_limit,
        config.output_slew, config.target_rate_limit};
    for (float value : values) if (!Finite(value)) return false;
    if (config.lambda <= 0 || config.k1 < 0 || config.k2 < 0 || config.boundary <= 0 ||
        config.compensation_limit < 0 || config.correction_limit <= 0 ||
        config.output_limit <= 0 || config.output_slew <= 0 || config.target_rate_limit <= 0) return false;
    config_ = config;
    configured_ = true;
    return true;
}

void Class_Linear_STA::Reset(bool preload_command)
{
    synced_ = false;
    debug_ = {};
    compensation_ = 0.0f;
    previous_goal_ = 0.0f;
    sync_limited_ = false;
    preload_command_ = preload_command;
}

float Class_Linear_STA::Calculate(float goal, float angle, float speed, float feedforward,
    float last_command, float dt)
{
    if (!configured_ || !Finite(goal) || !Finite(angle) || !Finite(speed) ||
        !Finite(feedforward) || !Finite(last_command) || !Finite(dt) ||
        dt < 0.0001f || dt > 0.01f) return Fail();
    debug_ = {};
    debug_.flags = LinearSTADebug::Active;
    const float previous = Clamp(last_command, config_.output_limit);
    const bool first = !synced_;
    // Goal rate is a one-cycle finite difference, with no position smoothing.
    // First entry/reset/source sync suppresses a fictitious rate across modes.
    // A discontinuous goal has no finite derivative: bound its rate contribution.
    const float raw_goal_rate = first ? 0.0f : (goal - previous_goal_) / dt;
    if (!Finite(raw_goal_rate)) return Fail();
    const float goal_rate = Clamp(raw_goal_rate, config_.target_rate_limit);
    if (goal_rate != raw_goal_rate) debug_.flags |= LinearSTADebug::TargetRateLimited;
    const float error = goal - angle;
    const float speed_target = config_.lambda * error + goal_rate;
    const float s = speed_target - speed;
    const float q = Clamp(s / config_.boundary, 1.0f);
    const float raw_correction = config_.k1 * std::sqrt(std::fabs(s)) * q;
    const float correction = Clamp(raw_correction, config_.correction_limit);
    if (!Finite(error) ||
        !Finite(speed_target) || !Finite(s) || !Finite(raw_correction)) return Fail();
    if (raw_correction != correction) debug_.flags |= LinearSTADebug::CorrectionLimited;
    if (first)
    {
        // A startup current is deliberately limited, NOT a measured holding
        // command. Cold entry starts z=0 and slews toward gravity+correction.
        const float desired = preload_command_ ? previous - feedforward - correction : 0.0f;
        if (!Finite(desired)) return Fail();
        compensation_ = Clamp(desired, config_.compensation_limit);
        sync_limited_ = desired != compensation_;
        synced_ = true;
        if (!preload_command_) debug_.flags |= LinearSTADebug::ColdStart;
    }
    if (sync_limited_) debug_.flags |= LinearSTADebug::SyncLimited;

    // Candidate integration; freeze only the increment worsening actuator
    // saturation/slew or correction clipping. Opposite increments can unwind.
    const float dz = first ? 0.0f : config_.k2 * dt * q;
    float next_z = Clamp(compensation_ + dz, config_.compensation_limit);
    if (!Finite(dz) || !Finite(compensation_ + dz)) return Fail();
    if (next_z != compensation_ + dz) debug_.flags |= LinearSTADebug::CompensationLimited;
    float requested = feedforward + correction + next_z;
    if (!Finite(requested)) return Fail();
    float output = LimitOutput(requested, previous, dt);
    const float blocked = requested - output;
    if ((blocked > 0.001f && dz > 0.0f) || (blocked < -0.001f && dz < 0.0f) ||
        (raw_correction - correction) * dz > 0.0f)
    {
        next_z = compensation_;
        requested = feedforward + correction + next_z;
        output = LimitOutput(requested, previous, dt);
    }
    if (!Finite(requested) || !Finite(output)) return Fail();
    if (requested != Clamp(requested, config_.output_limit)) debug_.flags |= LinearSTADebug::OutputLimited;
    if (output != Clamp(requested, config_.output_limit)) debug_.flags |= LinearSTADebug::SlewLimited;
    compensation_ = next_z;
    debug_.reference_angle = goal;
    previous_goal_ = goal; // commit only after a valid control calculation
    debug_.reference_speed = goal_rate;
    debug_.error = error;
    debug_.speed_target = speed_target;
    debug_.feedback_speed = speed;
    debug_.s = s;
    debug_.q = q;
    debug_.correction = correction;
    debug_.compensation = compensation_;
    debug_.feedforward = feedforward;
    debug_.requested = requested;
    debug_.output = output;
    debug_.dt = dt;
    return output;
}

const LinearSTADebug &Class_Linear_STA::Get_Debug() const
{ return debug_; }

void Class_Linear_STA::Invalidate()
{ Fail(); }

bool Class_Linear_STA::Finite(float value)
{
    static_assert(sizeof(float) == sizeof(uint32_t), "32-bit IEEE float required");
    uint32_t bits;
    __builtin_memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000U) != 0x7f800000U;
}

float Class_Linear_STA::Clamp(float value, float limit)
{ return value > limit ? limit : (value < -limit ? -limit : value); }

float Class_Linear_STA::LimitOutput(float requested, float previous, float dt) const
{
    return previous + Clamp(Clamp(requested, config_.output_limit) - previous,
                            config_.output_slew * dt);
}

float Class_Linear_STA::Fail()
{ Reset(false); debug_.flags = LinearSTADebug::Invalid; return 0.0f; }
