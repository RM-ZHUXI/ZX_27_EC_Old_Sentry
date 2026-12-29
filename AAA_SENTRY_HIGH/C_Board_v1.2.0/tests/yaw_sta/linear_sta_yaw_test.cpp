/* [Small-YAW STA 2026-11-26]
 * Host-side sanity check for the yaw Linear_STA parameter set.
 *
 * This does NOT test the gimbal state machine or hardware. It verifies the exact
 * yaw configuration values, the expected current profile at the design points,
 * cold-start/output-slew behavior and the reset/invalid-input contract of the
 * shared Class_Linear_STA kernel.
 *
 * Build (from C_Board_v1.2.0):
 *   g++ -std=c++11 -O2 -I User_Files/1_Middlleware/2_Algorithm/STA \
 *       tests/yaw_sta/linear_sta_yaw_test.cpp \
 *       User_Files/1_Middlleware/2_Algorithm/STA/alg_linear_sta.cpp \
 *       -o build/yaw_sta_host_test.exe
 */
#include "alg_linear_sta.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

namespace
{
/* Keep these values in sync with Gimbal_Tune::YAW_STA_* in rbt_gimbal.h.
 * The host test intentionally does not include rbt_gimbal.h because that header
 * pulls in the STM32 HAL/motor headers. */
constexpr float kYawLambda = 18.0f;
constexpr float kYawK1 = 300.0f;
constexpr float kYawK2 = 0.0f;
constexpr float kYawBoundary = 3.5f;
constexpr float kYawZMax = 2000.0f;
constexpr float kYawCorrectionMax = 12000.0f;
constexpr float kYawTargetRateLimit = 700.0f;
constexpr float kYawOutputLimit = 15000.0f;
constexpr float kYawOutputSlewPerSecond = 4000.0f / 0.002f;

bool Near(float a, float b, float tolerance = 0.05f)
{
    return std::fabs(a - b) <= tolerance;
}

LinearSTAConfig MakeYawConfig()
{
    LinearSTAConfig cfg;
    cfg.lambda = kYawLambda;
    cfg.k1 = kYawK1;
    cfg.k2 = kYawK2;
    cfg.boundary = kYawBoundary;
    cfg.target_rate_limit = kYawTargetRateLimit;
    cfg.compensation_limit = kYawZMax;
    cfg.correction_limit = kYawCorrectionMax;
    cfg.output_limit = kYawOutputLimit;
    cfg.output_slew = kYawOutputSlewPerSecond;
    return cfg;
}
}

int main()
{
    Class_Linear_STA sta;
    const LinearSTAConfig cfg = MakeYawConfig();
    assert(sta.Init(cfg));

    // Cold start at the synced target must not kick: output and z start at zero.
    {
        sta.Reset(false);
        const float u = sta.Calculate(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const LinearSTADebug &d = sta.Get_Debug();
        assert(Near(u, 0.0f, 0.001f));
        assert(Near(d.compensation, 0.0f, 0.001f));
        assert((d.flags & LinearSTADebug::ColdStart) != 0U);
        assert((d.flags & LinearSTADebug::Active) != 0U);
    }

    // 1 deg static error (s = lambda*e = 18 dps) matches the old P-P current,
    // because 1271 raw was the old 1 deg operating point and k1 ~= 1271/sqrt(18).
    {
        sta.Reset(false);
        const float u = sta.Calculate(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const LinearSTADebug &d = sta.Get_Debug();
        const float expected = kYawK1 * std::sqrt(kYawLambda * 1.0f);
        assert(Near(d.error, 1.0f));
        assert(Near(d.s, 18.0f));
        assert(Near(d.speed_target, 18.0f));
        assert(Near(d.correction, expected, 0.2f));
        assert(Near(u, expected, 0.2f));
        assert(expected > 1200.0f && expected < 1350.0f);
    }

    // 5 deg static error: s = 90 dps, c ~= 2846 raw, still below the 4000 raw/2ms slew.
    {
        sta.Reset(false);
        const float u = sta.Calculate(5.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const LinearSTADebug &d = sta.Get_Debug();
        assert(Near(d.s, 90.0f));
        assert(Near(d.correction, kYawK1 * std::sqrt(90.0f), 0.2f));
        assert(Near(u, d.correction, 0.2f));
    }

    // 20 deg error: s = 360 dps, c ~= 5692 raw; output must obey the 4000 raw/2ms slew
    // first, then reach the requested correction. This is the anti-kick guarantee.
    {
        sta.Reset(false);
        float u = sta.Calculate(20.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const float expected = kYawK1 * std::sqrt(360.0f);
        assert(Near(u, 4000.0f, 0.1f));
        assert(Near(sta.Get_Debug().correction, expected, 0.2f));
        assert((sta.Get_Debug().flags & LinearSTADebug::SlewLimited) != 0U);
        u = sta.Calculate(20.0f, 0.0f, 0.0f, 0.0f, u, 0.002f);
        assert(Near(u, expected, 0.2f)); // requested 5692 < 4000+4000, so it reaches in one step
    }

    // 100 deg error: s = 1800 dps, the sqrt correction would be ~12728 raw and must
    // clip at 12000 raw. Output still ramps by 4000 raw/2ms.
    {
        sta.Reset(false);
        float u = sta.Calculate(100.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const LinearSTADebug &d = sta.Get_Debug();
        assert(Near(d.correction, kYawCorrectionMax, 0.05f));
        assert((d.flags & LinearSTADebug::CorrectionLimited) != 0U);
        assert(Near(u, 4000.0f, 0.1f));
        u = sta.Calculate(100.0f, 0.0f, 0.0f, 0.0f, u, 0.002f);
        u = sta.Calculate(100.0f, 0.0f, 0.0f, 0.0f, u, 0.002f);
        assert(Near(u, kYawCorrectionMax, 0.05f));
        assert(u <= kYawOutputLimit);
    }

    // Boundary layer: for |s| < phi the correction is (k1/phi)*s*sqrt(|s|), not linear.
    // s = -1.75 dps (half boundary) -> q = -0.5, c ~= -198.4 raw.
    {
        sta.Reset(false);
        sta.Calculate(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const float u = sta.Calculate(0.0f, 0.0f, 1.75f, 0.0f, 0.0f, 0.002f);
        const LinearSTADebug &d = sta.Get_Debug();
        assert(Near(d.s, -1.75f));
        assert(Near(d.q, -0.5f));
        const float expected = -(kYawK1 / kYawBoundary) * 1.75f * std::sqrt(1.75f);
        assert(Near(d.correction, expected, 0.05f));
        assert(Near(u, expected, 0.05f));
    }

    // Target-rate feedforward: 1.3 deg in 2 ms = 650 dps, inside the 700 dps limit.
    {
        sta.Reset(false);
        sta.Calculate(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const float u = sta.Calculate(1.3f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const LinearSTADebug &d = sta.Get_Debug();
        assert(Near(d.reference_speed, 650.0f, 0.01f));
        assert((d.flags & LinearSTADebug::TargetRateLimited) == 0U);
        assert(Near(d.s, kYawLambda * 1.3f + 650.0f));
        assert(u <= 4000.0f + 0.1f);
    }

    // A target step faster than 700 dps must be clipped and reported.
    {
        sta.Reset(false);
        sta.Calculate(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        sta.Calculate(10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        const LinearSTADebug &d = sta.Get_Debug();
        assert(Near(d.reference_speed, kYawTargetRateLimit, 0.01f));
        assert((d.flags & LinearSTADebug::TargetRateLimited) != 0U);
    }

    // Reset after the compensation has learned a bias must clear z and the next
    // cold start must still ramp from the passed last command, not from old z.
    {
        LinearSTAConfig slow_cfg = cfg;
        slow_cfg.k2 = 90.0f;
        assert(sta.Init(slow_cfg));
        sta.Reset(false);
        sta.Calculate(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        for (int i = 0; i < 100; ++i)
        {
            sta.Calculate(5.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        }
        assert(sta.Get_Debug().compensation > 10.0f);
        sta.Reset(false);
        assert(Near(sta.Get_Debug().compensation, 0.0f, 0.001f));
        const float u = sta.Calculate(20.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f);
        assert(Near(sta.Get_Debug().compensation, 0.0f, 0.001f));
        assert(Near(u, 4000.0f, 0.1f)); // pure sqrt correction and slew, no z preload
    }

    // Invalid inputs must fail closed: zero output and Invalid flag.
    {
        const float bad = std::numeric_limits<float>::quiet_NaN();
        sta.Reset(false);
        assert(Near(sta.Calculate(bad, 0.0f, 0.0f, 0.0f, 0.0f, 0.002f), 0.0f, 0.001f));
        assert((sta.Get_Debug().flags & LinearSTADebug::Invalid) != 0U);
        sta.Reset(false);
        assert(Near(sta.Calculate(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.00001f), 0.0f, 0.001f));
        assert((sta.Get_Debug().flags & LinearSTADebug::Invalid) != 0U);
    }

    std::printf("yaw_sta_host_test PASS\n");
    return 0;
}
