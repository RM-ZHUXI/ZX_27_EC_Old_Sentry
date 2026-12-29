#include "alg_linear_sta.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

static bool near(float a, float b, float tolerance = 0.002f)
{ return std::fabs(a-b) <= tolerance; }

int main()
{
    LinearSTAConfig cfg;
    Class_Linear_STA sta;
    assert(sta.Calculate(0,0,0,2000,2000,.002f) == 0); // init required
    assert(sta.Init(cfg));
    // Valid warm transition: preserve command even with gravity/model offset.
    assert(near(sta.Calculate(10,0,0,2400,1500,.002f),1500));
    assert(near(sta.Get_Debug().compensation,1500-2400-cfg.k1*std::sqrt(80.f)));
    assert(sta.Get_Debug().reference_angle == 10);
    // Goal steps/reversals are visible in the SAME cycle, independent of dt.
    // Position stays direct; target-rate pulses are bounded and reported.
    float command = 1500;
    float previous_goal = 10;
    for (int i=0;i<12000;++i)
    {
        const float dt = (i%2) ? .002f : .004f;
        const float goal = i<3000 ? 31.7f : (i<6000 ? -21.f : 5.f);
        const float previous = command;
        command = sta.Calculate(goal,0,0,2400,command,dt);
        const auto d = sta.Get_Debug();
        assert(d.flags & LinearSTADebug::Active);
        assert(d.reference_angle == goal);
        const float raw_rate = (goal-previous_goal)/dt;
        const float rate = std::fmax(-cfg.target_rate_limit,std::fmin(cfg.target_rate_limit,raw_rate));
        assert(near(d.reference_speed,rate));
        assert(bool(d.flags & LinearSTADebug::TargetRateLimited) == (rate != raw_rate));
        assert(near(d.error,goal));
        assert(near(d.speed_target,cfg.lambda*goal+rate));
        assert(near(d.s,cfg.lambda*goal+rate));
        previous_goal = goal;
        assert(std::fabs(d.correction) <= 1500);
        assert(std::fabs(d.compensation) <= 2100);
        assert(std::fabs(command) <= 12000);
        assert(std::fabs(command-previous) <= cfg.output_slew*dt+.01f);
    }
    // Velocity damping brakes when the measured speed exceeds lambda*error.
    sta.Calculate(5,0,100,2400,command,.002f);
    assert(near(sta.Get_Debug().s,-60));
    assert(sta.Get_Debug().correction < 0);

    // A perfectly followed constant-rate trajectory has zero position and speed error.
    sta.Reset(false);
    sta.Calculate(0,0,20,2000,2000,.002f);
    assert(sta.Get_Debug().reference_speed == 0); // no history at cold entry
    command=2000;
    float ramp=0;
    for(int i=0;i<100;++i) {
        const float dt=(i%2) ? .002f : .004f;
        ramp += 20*dt;
        command=sta.Calculate(ramp,ramp,20,2000,command,dt);
        assert(near(sta.Get_Debug().reference_speed,20));
        assert(near(sta.Get_Debug().s,0));
    }
    // Holding the goal stops its rate immediately; moving rotor must be braked.
    sta.Calculate(ramp,ramp,20,2000,command,.002f);
    assert(sta.Get_Debug().reference_speed==0);
    assert(near(sta.Get_Debug().s,-20));
    sta.Calculate(ramp-.04f,ramp-.04f,-20,2000,command,.002f);
    assert(near(sta.Get_Debug().s,0));
    // Reset/source synchronization must never differentiate across a coordinate jump.
    sta.Reset(); sta.Calculate(-15,-15,0,2000,command,.002f);
    assert(sta.Get_Debug().reference_speed==0);
    // Clipped rate uses the NEW goal as history, so a step creates no persistent pulse.
    sta.Calculate(15,15,0,2000,command,.002f);
    assert(sta.Get_Debug().reference_speed==cfg.target_rate_limit);
    sta.Calculate(15,15,0,2000,command,.002f);
    assert(sta.Get_Debug().reference_speed==0);

    // Impossible warm preload is flagged, but still obeys the current slew.
    sta.Reset();
    assert(near(sta.Calculate(0,0,0,5000,0,.002f),300));
    assert(sta.Get_Debug().flags & LinearSTADebug::SyncLimited);
    assert(sta.Get_Debug().flags & LinearSTADebug::SlewLimited);

    // Total-output saturation must freeze integration pushing further outward.
    cfg.output_limit=100; cfg.k1=0; cfg.k2=1000;
    assert(sta.Init(cfg));
    sta.Calculate(0,0,0,100,100,.002f);
    for(int i=0;i<100;++i) sta.Calculate(0,0,-10,100,100,.002f);
    assert(near(sta.Get_Debug().compensation,0));
    // Reverse error must immediately unload compensation and reduce output.
    assert(sta.Calculate(0,0,10,100,100,.002f) < 100);
    assert(sta.Get_Debug().compensation < 0);

    // Slew saturation must also freeze outward integration; no artificial winding.
    cfg = LinearSTAConfig{}; cfg.output_slew=10;
    assert(sta.Init(cfg)); sta.Calculate(0,0,0,1000,1000,.002f);
    command=sta.Calculate(0,0,-100,1000,1000,.002f);
    assert(near(command,1000.02f));
    assert(near(sta.Get_Debug().compensation,0));
    assert(sta.Get_Debug().flags & LinearSTADebug::SlewLimited);

    // Correction clipping does not let z hide an indefinitely clipped correction.
    cfg = LinearSTAConfig{}; cfg.correction_limit=10;
    assert(sta.Init(cfg)); sta.Calculate(0,0,0,1000,1000,.002f);
    sta.Calculate(0,0,-100,1000,1000,.002f);
    assert(sta.Get_Debug().flags & LinearSTADebug::CorrectionLimited);
    assert(near(sta.Get_Debug().compensation,0));

    // Zero gains are valid for commissioning; NaN/Inf/invalid dt must fail closed.
    cfg = LinearSTAConfig{}; cfg.k1=0; cfg.k2=0;
    assert(sta.Init(cfg));
    const float bad[] = {std::numeric_limits<float>::quiet_NaN(),
                        std::numeric_limits<float>::infinity(),
                        -std::numeric_limits<float>::infinity()};
    for (float value: bad)
    {
        assert(!Class_Linear_STA::Finite(value));
        for(int input=0;input<6;++input)
        {
            float a[]={0,0,0,1000,1000,.002f}; a[input]=value;
            assert(sta.Calculate(a[0],a[1],a[2],a[3],a[4],a[5]) == 0);
            assert(sta.Get_Debug().flags == LinearSTADebug::Invalid);
        }
        cfg.target_rate_limit=value; assert(!sta.Init(cfg));
        cfg.target_rate_limit=371;
        cfg.k1=value; assert(!sta.Init(cfg));
        cfg.k1=0; assert(sta.Init(cfg));
    }
    cfg.target_rate_limit=0; assert(!sta.Init(cfg));
    cfg.target_rate_limit=-1; assert(!sta.Init(cfg));
    cfg.target_rate_limit=371; assert(sta.Init(cfg));
    // Finite input subtraction/division overflow must not be masked by rate clipping.
    sta.Calculate(-3.e38f,-3.e38f,0,1000,1000,.002f);
    assert(sta.Calculate(3.e38f,3.e38f,0,1000,1000,.002f)==0);
    assert(sta.Get_Debug().flags==LinearSTADebug::Invalid);
    sta.Calculate(5,5,0,1000,1000,.002f);
    assert(sta.Get_Debug().reference_speed==0);
    assert(sta.Calculate(0,0,0,1000,1000,0) == 0);
    assert(sta.Calculate(0,0,0,1000,1000,.05f) == 0);
    // Fault/reset recovery is a cold start: no stale or startup-current preload.
    assert(near(sta.Calculate(10,5,0,2000,1700,.002f),2000));
    assert(near(sta.Get_Debug().reference_angle,10));
    assert(near(sta.Get_Debug().compensation,0));
    assert(sta.Get_Debug().flags & LinearSTADebug::ColdStart);
    sta.Reset(false);
    assert(near(sta.Calculate(0,0,0,2400,900,.002f),1200));
    assert(sta.Get_Debug().compensation==0); // Never lock in the 900-raw startup limit.
    sta.Reset(); assert(sta.Get_Debug().flags==0);
    std::puts("STA tests passed: transitions, direct goal, bounded goal rate, tracking and velocity damping, saturation/unwind, invalid input, reset.");
}
