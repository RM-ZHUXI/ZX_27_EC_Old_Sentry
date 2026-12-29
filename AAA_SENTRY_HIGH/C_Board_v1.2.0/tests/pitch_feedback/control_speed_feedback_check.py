"""Host checks for production pitch STA integration and the preserved PID fallback.

Compile the production pitch controller methods and PID implementation with
minimal hardware declarations. This checks control software, not motor dynamics.
With --legacy-pid, an optional 12-column log checks I9 reaches PID_Speed.Now;
its 50 ms samples are not a 2 ms closed-loop simulation.
"""

import argparse
import os
from pathlib import Path
import shutil
import subprocess


ROOT = Path(__file__).resolve().parents[2]
USER = ROOT / "User_Files"
MOTOR = USER / "3_Robot/Gimbal/Gimbal_Motor"
PID = USER / "1_Middlleware/2_Algorithm/PID"


def block(text, marker):
    start = text.index(marker)
    opening = text.index("{", start)
    depth = 0
    for end in range(opening, len(text)):
        if text[end] == "{":
            depth += 1
        elif text[end] == "}":
            depth -= 1
            if depth == 0:
                return text[start:end + 1]
    raise ValueError(f"Unclosed production block: {marker}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", help="Host g++ executable, when PATH has another toolchain")
    parser.add_argument("--output-dir", type=Path, help="Put generated host test files outside the source tree")
    parser.add_argument("--legacy-pid", action="store_true", help="Check preserved PID fallback using an extracted copy")
    parser.add_argument("--optimization", choices=["O0", "Ofast"], default="O0")
    parser.add_argument("log", nargs="?", help="Optional 12-column pitch log")
    args = parser.parse_args()
    compiler = args.compiler or shutil.which("g++")
    if not compiler:
        raise SystemExit("A host g++ compiler is required on PATH.")
    output = args.output_dir.resolve() if args.output_dir else ROOT / "build/pitch_speed_feedback_host"
    output.mkdir(parents=True, exist_ok=True)
    stubs = output / "stubs"
    stubs.mkdir(exist_ok=True)
    (stubs / "main.h").write_text("#pragma once\n#include <cstdint>\n", encoding="utf-8")
    (stubs / "drv_math.h").write_text(
        "#pragma once\n#include <cmath>\n"
        "inline float Math_Abs(float x) { return std::fabs(x); }\n"
        "inline void Math_Constrain(float* x, float lo, float hi) {\n"
        "  if (*x < lo) *x = lo; else if (*x > hi) *x = hi;\n}\n",
        encoding="utf-8",
    )
    source = (MOTOR / "rbt_gimbal_motor.cpp").read_text(encoding="utf-8-sig")
    header = (MOTOR / "rbt_gimbal_motor.h").read_text(encoding="utf-8-sig")
    tuning = (USER / "3_Robot/Gimbal/rbt_gimbal.h").read_text(encoding="utf-8-sig")
    if args.legacy_pid:
        tuning = tuning.replace("PITCH_USE_LINEAR_STA = true", "PITCH_USE_LINEAR_STA = false")
    config = (USER / "5_Task/task_config.h").read_text(encoding="utf-8-sig")
    zero = next(line for line in config.splitlines()
                if line.startswith("#define USER_TASK_GIMBAL_PITCH_TARGET_ZERO_DEG"))
    declarations = r"""
#include <cassert>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#include "alg_PID.h"
#include "alg_linear_sta.h"
struct CAN_HandleTypeDef {};
struct Struct_DM_MIT_Limit {};
struct Class_DM_4310 {};
struct Struct_DM_Motor_Data {
    float Pos = 0, Vel = 0;
    double Angle_Total = 0;
    uint8_t Err = 0, T_MOS = 0, T_Rotor = 0;
    uint32_t Last_Rx_Tick = 0;
};
// The normal cascade does not execute a Class_Filter_LowPass method.
// Init_Control only initializes the separate homing-current filter.
struct Class_Filter_LowPass { void Init(float, float) {} };
"""
    pieces = [declarations, zero, block(tuning, "namespace Gimbal_Tune"),
              block(tuning, "namespace Gimbal_Fixed"),
              block(header, "struct Struct_Gimbal_Pitch_Control_Output") + ";",
              block(header, "class Class_Gimbal_Pitch_Motor") + ";"]
    for marker in ["static float Clamp_Float(",
                   "static float Calc_Pitch_Current_Feedforward_Internal(",
                   "static float Move_Towards_Float(",
                   "void Class_Gimbal_Pitch_Motor::Init_Control(",
                   "void Class_Gimbal_Pitch_Motor::Reset_Control(",
                   "void Class_Gimbal_Pitch_Motor::Sync_Control(",
                   "float Class_Gimbal_Pitch_Motor::Get_Control_Speed_Target(",
                   "float Class_Gimbal_Pitch_Motor::Get_Control_Speed_Feedback(",
                   "Struct_Gimbal_Pitch_Control_Output Class_Gimbal_Pitch_Motor::Calculate_Startup_Control(",
                   "Struct_Gimbal_Pitch_Control_Output Class_Gimbal_Pitch_Motor::Calculate_Cascade_Control("]:
        pieces.append(block(source, marker))
    pieces.append(r"""
static bool near(float a, float b) { return std::fabs(a - b) < 0.001f; }
int main(int argc, char** argv) {
    Class_Gimbal_Pitch_Motor motor;
    motor.Init_Control(0.002f);
    for (float speed : {400.f,-400.f}) {
        const auto startup=motor.Calculate_Startup_Control(0,speed);
        const float requested=Calc_Pitch_Current_Feedforward_Internal(0)
            - Gimbal_Fixed::PITCH_STARTUP_DAMPING_RAW_PER_DPS*speed;
        const float expected=std::fmax(-Gimbal_Fixed::PITCH_STARTUP_CURRENT_LIMIT_RAW,
            std::fmin(Gimbal_Fixed::PITCH_STARTUP_CURRENT_LIMIT_RAW,requested));
        assert(near(startup.output_current_raw,expected));
    }
    motor.Reset_Control();
    if (Gimbal_Tune::PITCH_USE_LINEAR_STA) {
        motor.Last_Output_Raw = 1500;
        auto sta_step = [&](float target, float angle, float speed, float source=2.f, float dt=.002f) {
            auto result = motor.Calculate_Cascade_Control(target,angle,speed,source,dt);
            motor.Last_Output_Raw = static_cast<int16_t>(result.output_current_raw);
            return result;
        };
        auto result = sta_step(10,0,0);
        assert(near(result.output_current_raw,1800)); // cold: slew to FF, not preload old startup current
        assert(motor.Get_STA_Debug().compensation==0);
        assert(motor.Get_STA_Debug().flags & LinearSTADebug::ColdStart);
        assert(near(motor.Get_STA_Debug().reference_angle,10));
        assert(motor.Get_STA_Debug().reference_speed==0);
        assert(near(result.gravity_current_raw,2150));
        assert(near(Calc_Pitch_Current_Feedforward_Internal(-15),2413.20528f));
        assert(near(Calc_Pitch_Current_Feedforward_Internal(25),1399.15730f));
        assert(Calc_Pitch_Current_Feedforward_Internal(-15) > Calc_Pitch_Current_Feedforward_Internal(0));
        assert(Calc_Pitch_Current_Feedforward_Internal(0) > Calc_Pitch_Current_Feedforward_Internal(25));
        sta_step(10,0,250);
        assert(near(motor.Get_Control_Speed_Feedback(),250));
        assert(motor.Get_STA_Debug().correction < 0);
        sta_step(10,0,-120);
        assert(motor.Get_STA_Debug().correction > 0);
        // Preserve both signs above the former 320 dps feedback clamp.
        for (float speed : {319.f,320.f,321.f,400.f,1000.f,-321.f,-400.f,-1000.f}) {
            sta_step(10,0,speed);
            assert(near(motor.Get_Control_Input_Speed(),speed));
            assert(near(motor.Get_Control_Speed_Feedback(),speed));
            assert(near(motor.Get_STA_Debug().s,motor.Get_Control_Speed_Target()-speed));
        }
        // Regression: target +350, feedback +400 must brake (s=-50), not accelerate.
        // A 0.7 degree step over 2 ms requests 350 dps; angle follows goal so e=0.
        for (float direction : {1.f,-1.f}) {
            motor.Reset_Control();
            sta_step(0,0,0);
            sta_step(.7f*direction,.7f*direction,400.f*direction);
            assert(near(motor.Get_Control_Speed_Target(),350.f*direction));
            assert(near(motor.Get_STA_Debug().s,-50.f*direction));
            assert(motor.Get_STA_Debug().correction*direction<0);
        }
        for(float invalid : {std::numeric_limits<float>::quiet_NaN(),
                             std::numeric_limits<float>::infinity()}) {
            for (int channel=0; channel<5; ++channel) {
                float a[]={10,0,0,2,.002f}; a[channel]=invalid;
                result=sta_step(a[0],a[1],a[2],a[3],a[4]);
                assert(result.output_current_raw==0);
                assert(motor.Get_STA_Debug().flags==LinearSTADebug::Invalid);
                sta_step(10,0,0);
                assert(motor.Get_STA_Debug().reference_speed==0);
            }
        }
        motor.Last_Output_Raw=1500;
        // Coordinate-source change preserves the direct goal and preloads output compensation.
        sta_step(-10,5,0,1);
        assert(near(motor.Get_STA_Debug().reference_angle,-10));
        assert(motor.Get_STA_Debug().reference_speed==0);
        assert(near(motor.Get_STA_Debug().output,1500));
        motor.Sync_Control(-20,0,1);
        sta_step(-20,8,0,1);
        assert(near(motor.Get_STA_Debug().reference_angle,-20));
        assert(motor.Get_STA_Debug().reference_speed==0);
        sta_step(-19.96f,-19.96f,20,1);
        assert(near(motor.Get_STA_Debug().reference_speed,20));
        assert(near(motor.Get_STA_Debug().s,0));
        assert(near(motor.Get_Control_Speed_Target(),20));
        sta_step(20,0,0,1);
        assert(near(motor.Get_STA_Debug().reference_speed,Gimbal_Tune::PITCH_STA_TARGET_RATE_LIMIT_DPS));
        assert(motor.Get_STA_Debug().flags & LinearSTADebug::TargetRateLimited);
        assert(near(motor.Get_Control_Speed_Target(),Gimbal_Tune::PITCH_STA_LAMBDA*20+Gimbal_Tune::PITCH_STA_TARGET_RATE_LIMIT_DPS));
        sta_step(20,0,0,1);
        assert(motor.Get_STA_Debug().reference_speed==0);
        motor.Reset_Control();
        assert(motor.Get_STA_Debug().flags==0);
        float previous=motor.Last_Output_Raw;
        for(int i=0;i<500;++i) {
            result=sta_step(i<250 ? 37.f : -21.f,0,i<250 ? -1000.f : 1000.f,1);
            assert(std::fabs(result.output_current_raw)<=12000);
            assert(std::fabs(result.output_current_raw-previous)<=300.01f);
            previous=motor.Last_Output_Raw;
        }
        std::cout << "PASS: production STA integration, unclipped speed, overspeed correction direction, transitions, source switch, invalid input and output protections\n";
        return 0;
    }
    auto step = [&](float speed, float source = 2.0f) {
        return motor.Calculate_Cascade_Control(0, 0, speed, source, 0.002f);
    };

    // A fresh control cycle must use a nonzero measured speed immediately.
    auto out = step(120);
    assert(near(motor.Get_Speed_PID().Get_Now(), 120));
    assert(motor.Get_Speed_PID().Get_Out() < 0);

    // Reversing measured motion must reverse speed correction immediately.
    const float prior_current = out.output_current_raw;
    out = step(-120);
    assert(near(motor.Get_Speed_PID().Get_Now(), -120));
    assert(motor.Get_Speed_PID().Get_Out() > 0);
    assert(std::fabs(out.output_current_raw - prior_current) <= 300.01f);

    // Changing angle alone must not manufacture the speed feedback.
    motor.Calculate_Cascade_Control(20, 20, 8, 2, 0.002f);
    assert(near(motor.Get_Speed_PID().Get_Now(), 8));

    // Feedback stays truthful above the old 320 dps limit, in both directions.
    for (float speed : {321.f,400.f,1000.f,-321.f,-400.f,-1000.f}) {
        // Isolate each zero-angle case from prior angle-derivative and integral history.
        motor.Reset_Control();
        step(speed);
        assert(near(motor.Get_Speed_PID().Get_Now(), speed));
        assert(motor.Get_Speed_PID().Get_Out()*speed < 0);
    }

    // Reset, sync and source changes must not retain an old measured speed.
    motor.Reset_Control();
    assert(near(motor.Get_Speed_PID().Get_Now(), 0));
    step(-60);
    assert(near(motor.Get_Speed_PID().Get_Now(), -60));
    motor.Sync_Control(0, 99, 2);
    step(-87);
    assert(near(motor.Get_Speed_PID().Get_Now(), -87));
    step(70, 1);
    assert(near(motor.Get_Speed_PID().Get_Now(), 70));

    // Invalid input must stop output and permit a clean valid recovery.
    for (float invalid : {std::numeric_limits<float>::quiet_NaN(),
                          std::numeric_limits<float>::infinity(),
                          -std::numeric_limits<float>::infinity()}) {
        out = step(invalid);
        assert(near(out.output_current_raw, 0));
        assert(near(out.target_current_raw, 0));
        assert(near(motor.Get_Speed_PID().Get_Now(), 0));
        step(35);
        assert(near(motor.Get_Speed_PID().Get_Now(), 35));
    }

    // Existing total-current and per-cycle output limits remain active.
    out = step(0);
    float previous = out.output_current_raw;
    for (int i = 0; i < 200; ++i) {
        out = step(i < 100 ? -1000 : 1000);
        assert(std::fabs(out.output_current_raw) <= 12000.01f);
        assert(std::fabs(out.output_current_raw - previous) <= 300.01f);
        previous = out.output_current_raw;
    }

    size_t routed = 0;
    if (argc > 1) {
        std::ifstream log(argv[1]);
        assert(log.good());
        std::string line, field;
        motor.Reset_Control();
        while (std::getline(log, line)) {
            if (line.find_first_not_of("\r\n \t") == std::string::npos) continue;
            std::stringstream csv(line);
            std::vector<float> columns;
            while (std::getline(csv, field, ',')) columns.push_back(std::stof(field));
            assert(columns.size() == 12);
            if (columns[11] != 1) continue;
            motor.Calculate_Cascade_Control(columns[5], columns[7], columns[9], 2, 0.002f);
            const float expected = std::fabs(columns[9]) < Gimbal_Tune::PITCH_SPEED_MEAS_NOISE_GATE_DPS ? 0.0f : columns[9];
            assert(near(motor.Get_Speed_PID().Get_Now(), expected));
            ++routed;
        }
    }
    std::cout << "PASS: production controller feedback, reversal, reset, invalid input, "
                 "current protections; log input-routing rows=" << routed << '\n';
}
""")
    test_source = output / "control_speed_feedback_host.cpp"
    test_source.write_text("\n".join(pieces), encoding="utf-8")
    executable = output / ("control_speed_feedback_host.exe" if os.name == "nt" else "control_speed_feedback_host")
    environment = os.environ.copy()
    environment["PATH"] = str(Path(compiler).parent) + os.pathsep + environment.get("PATH", "")
    subprocess.run([compiler, "-std=c++17", "-" + args.optimization, "-I" + str(stubs),
                    "-I" + str(USER / "1_Middlleware/2_Algorithm/STA"),
                    "-I" + str(PID), str(test_source), str(PID / "alg_PID.cpp"),
                    str(USER / "1_Middlleware/2_Algorithm/STA/alg_linear_sta.cpp"),
                    "-o", str(executable)], check=True, env=environment)
    # Read optional external logs in Python so the host program receives a local ASCII path.
    arguments = []
    if args.log:
        log_copy = output / "input_log.csv"
        log_copy.write_bytes(Path(args.log).read_bytes())
        arguments.append(str(log_copy))
    subprocess.run([str(executable), *arguments], check=True, env=environment)


if __name__ == "__main__":
    main()
