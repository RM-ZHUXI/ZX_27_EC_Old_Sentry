#ifndef ALG_LINEAR_STA_H
#define ALG_LINEAR_STA_H

#include <cstdint>

// Scalar position controller. Degrees, degrees/second, COMMAND current raw.
// Positive command must increase measured velocity. No motor/HAL dependency.
// Smoothed discrete STA: this implementation does not claim exact finite-time convergence.
struct LinearSTAConfig
{
    float lambda = 8.0f;
    float k1 = 80.0f;
    float k2 = 40.0f;
    float boundary = 3.0f;
    float target_rate_limit = 371.0f; // deg/s; limits goal derivative, NOT lambda*error + goal_rate
    float compensation_limit = 2100.0f;
    float correction_limit = 1500.0f;
    float output_limit = 12000.0f;
    float output_slew = 150000.0f;
};

struct LinearSTADebug
{
    enum : uint32_t { Active = 1, CorrectionLimited = 2, OutputLimited = 4,
        SlewLimited = 8, CompensationLimited = 16, SyncLimited = 32, Invalid = 64,
        ColdStart = 128, TargetRateLimited = 256 };
    float reference_angle = 0.0f; // direct goal; retained telemetry field
    float reference_speed = 0.0f; // bounded finite difference of the direct goal, deg/s
    float error = 0.0f;
    float speed_target = 0.0f;
    float feedback_speed = 0.0f;
    float s = 0.0f;
    float q = 0.0f;
    float correction = 0.0f;
    float compensation = 0.0f;
    float feedforward = 0.0f;
    float requested = 0.0f;
    float output = 0.0f;
    float dt = 0.0f;
    uint32_t flags = 0;
};

class Class_Linear_STA
{
public:
    bool Init(const LinearSTAConfig &config);

    void Reset(bool preload_command = true);

    // Every cycle uses the direct goal, including cold/warm entry.
    // Warm synchronization preloads compensation, never changes the position goal.
    // last_command is the CAN command buffer value, never measured current.
    float Calculate(float goal, float angle, float speed, float feedforward,
                    float last_command, float dt);

    const LinearSTADebug &Get_Debug() const;
    void Invalidate();
    // Bit check remains effective with the project's Release -ffast-math.
    static bool Finite(float value);

private:
    static float Clamp(float value, float limit);
    float LimitOutput(float requested, float previous, float dt) const;
    float Fail();
    LinearSTAConfig config_;
    LinearSTADebug debug_;
    float compensation_ = 0.0f;
    float previous_goal_ = 0.0f;
    bool configured_ = false, synced_ = false, sync_limited_ = false;
    bool preload_command_ = true;
};

#endif
