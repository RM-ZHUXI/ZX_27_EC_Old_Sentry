"""Exercise the 38-channel STA snapshot, CAN sender/receiver and DMA framing.

Run with Python; --compiler may select a working native g++.
This extracts the production functions, stubs hardware only, and never runs motor control.
"""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
LOW = ROOT.parents[1] / "AAA_SENTRY_LOW/Soilder/User_File"
LINK = ROOT / "User_Files/4_Interaction"


def block(text, signature):
    start = text.index(signature)
    end = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


def source():
    upper = (LINK / "ita_board_link.cpp").read_text(encoding="utf-8-sig")
    header = (LINK / "ita_board_link.h").read_text(encoding="utf-8-sig")
    lower = (LOW / "4_Interaction/ita_robot.cpp").read_text(encoding="utf-8-sig")
    task = (ROOT / "User_Files/5_Task/task_config.cpp").read_text(encoding="utf-8-sig")
    packet_name = "Struct_BoardLink_Slave_To_Master_Big_Yaw_PID"
    packet = block(header, "struct " + packet_name)
    assert packet == block(lower, "struct " + packet_name), "Upper/lower wire layout differs"
    ids = dict(re.findall(r"#define (BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_\w+)\s+(0x[0-9A-Fa-f]+U)", header))
    assert ids["BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_PID"] == "0x317U"
    assert "case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_PID:" in (
        ROOT / "User_Files/5_Task/task_callback.cpp").read_text(encoding="utf-8-sig")
    pending = "\n".join(re.findall(r"^    (?:float|uint16_t|uint8_t|uint32_t) Big_Yaw_PID_Pending_[^;]+;", header, re.M))
    debug = "\n".join(re.findall(
        r"^    (?:float|uint32_t|bool) (?:Big_Yaw_PID_\w+|Rx_Big_Yaw_PID_Count|Last_Rx_Big_Yaw_PID_Tick)[^;]+;", header, re.M))
    preamble = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>
#include <cstdio>
#include "alg_linear_sta.h"
#define USER_TASK_DEBUG_PITCH_FEEDBACK_ONLY 1
#define USER_TASK_ENABLE_VOFA_DEBUG 1
#define USER_TASK_ENABLE_VT13_REMOTE 1
#define USER_TASK_ENABLE_DR16_REMOTE 1
static uint32_t tick = 1000, irq_mask = 0, mailboxes = 3;
uint32_t HAL_GetTick() { return tick; }
uint32_t __get_PRIMASK() { return irq_mask; }
void __disable_irq() { irq_mask = 1; }
void __set_PRIMASK(uint32_t v) { irq_mask = v; }
struct Struct_CAN_Rx_Buffer {
    struct { uint32_t StdId = 0, DLC = 0; } Header;
    uint8_t Data[8] = {};
};
int hcan2;
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(void*) { return mailboxes; }
static std::vector<Struct_CAN_Rx_Buffer> wire;
uint8_t CAN_Send_Data(void*, uint16_t id, uint8_t* bytes, uint16_t size) {
    assert(size == 8); Struct_CAN_Rx_Buffer frame;
    frame.Header.StdId = id; frame.Header.DLC = size;
    std::memcpy(frame.Data, bytes, size); wire.push_back(frame); return 0;
}
struct FakePID {
    float target = 0, now = 0;
    float Get_Target() const { return target; }
    float Get_Now() const { return now; }
};
struct { FakePID PID_Only_Angle; } motor_yaw;
float BoardLink_Big_Yaw_Control_World_Omega_Rad_S = 0;
float BoardLink_Big_Yaw_Rate_Dps = 0;
bool BoardLink_Big_Yaw_Imu_Online = true;
struct FakePitchMotor {
    FakePID speed;
    LinearSTADebug sta;
    volatile int16_t Feedback_Current_Raw = 0;
    int16_t Last_Output_Raw = -12000; // Distinct command must never replace feedback telemetry.
    FakePID& Get_Speed_PID() { return speed; }
    float Get_Control_Speed_Target() const { return speed.target; }
    float Get_Control_Speed_Feedback() const { return speed.now; }
    const LinearSTADebug &Get_STA_Debug() const { return sta; }
    float Get_Control_Input_Speed() const { return 456.f; }
    uint32_t Get_Control_Sequence() const { return 789; }
};
struct FakeGimbal {
    FakePitchMotor Pitch_Motor;
    FakePID PID_Yaw_Out, PID_Yaw_In;
    float target = 10, now = 11;
    // [Small-YAW STA 2026-11-26] I8~I11 now come from the active controller signals,
    // not PID_Yaw_Out/In (which stay 0 in STA mode).
    float yaw_target = 30, yaw_feedback = 31, yaw_target_speed = 32, yaw_feedback_speed = 33;
    float Get_Target_Pitch() const { return target; }
    float Get_Debug_Pitch_Feedback_Deg() const { return now; }
    float Get_Debug_Pitch_Feedback_Source() const { return 2.f; }
    float Get_Target_Yaw() const { return yaw_target; }
    float Get_Debug_Yaw_Feedback_Deg() const { return yaw_feedback; }
    float Get_Debug_Yaw_Target_Speed() const { return yaw_target_speed; }
    float Get_Debug_Yaw_Feedback_Dps() const { return yaw_feedback_speed; }
};
struct FakeFrictionMotor {
    float rpm = 0;
    float Get_Now_Filter_RPM() const { return rpm; }
};
struct FakeFeederMotor {
    float omega = 0;
    float Get_Now_Omega() const { return omega; }
};
struct FakeBooster {
    float Target_Friction_Left_Command = 40, Target_Friction_Right_Command = 42;
    FakeFrictionMotor Motor_Friction_Left, Motor_Friction_Right;
    FakePID PID_Feeder;
    FakeFeederMotor Motor_Feeder;
};
constexpr int VT13_Status_ENABLE = 0, DR16_Status_ENABLE = 1;
struct FakeRemote {
    int status = -1;
    float x = 0;
    int Get_Status() const { return status; }
    float Get_Right_X() const { return x; }
};
struct FakeDualYaw {
    double Gun_Yaw_Target_Total_Deg = 721.25;
};
struct { FakeGimbal Gimbal; FakeBooster Booster; FakeDualYaw Dual_Yaw; FakeRemote DR16, VT13; } Robot;
struct FakeVofa {
    static constexpr int Max_Channels = 38;
    std::vector<float> channels;
    void TrySendData(const float* values, int count) {
        assert(irq_mask == 0); channels.assign(values, values + count);
    }
} Vofa_Debug_Object;
using mod_Vofa = FakeVofa;
'''
    preamble += "\n".join("constexpr uint16_t " + key + " = " + value + ";" for key, value in ids.items())
    preamble += "\n#pragma pack(push, 1)\n" + packet + ";\n#pragma pack(pop)\n"
    preamble += "static_assert(sizeof(" + packet_name + ")==8,\"wire size\");\n"
    for name, size in [("Referee_Base", 6), ("Big_Yaw_State", 8), ("Bullet_Speed", 4)]:
        preamble += f"struct Struct_BoardLink_Slave_To_Master_{name} {{ uint8_t bytes[{size}]; }};\n"
    preamble += "struct DebugInfo {\n" + debug + "\n} BoardLink_Debug_Info;\n"
    preamble += "class Class_Board_Link { public:\n" + pending + r'''
    void Update_Big_Yaw_PID_Frame(const uint8_t*);
    void CAN_RxCpltCallback(Struct_CAN_Rx_Buffer*);
    void Update_Referee_From_Base_Frame(const uint8_t*) {}
    void Update_Big_Yaw_State_Frame(const uint8_t*) {}
    void Update_Bullet_Speed_Frame(const uint8_t*) {}
};
'''
    production = "\n".join([
        block(lower, "static void Send_Big_Yaw_PID_Telemetry_To_UpperBoard()"),
        block(upper, "void Class_Board_Link::Update_Big_Yaw_PID_Frame("),
        block(upper, "void Class_Board_Link::CAN_RxCpltCallback("),
        block(task, "static float User_Task_Read_Right_Stick_X()"),
        block(task, "static void User_Task_Debug_Output()"),
    ])
    checks = r'''
bool near(float a, float b) { return std::fabs(a-b) < 0.001f; }
void fragment(Class_Board_Link& link, uint16_t seq, uint8_t index, float value,
              uint8_t valid = 1, uint32_t dlc = 8, uint32_t id = 0x317) {
    Struct_BoardLink_Slave_To_Master_Big_Yaw_PID p{value, seq, index, valid};
    Struct_CAN_Rx_Buffer f; f.Header.StdId = id; f.Header.DLC = dlc;
    std::memcpy(f.Data, &p, 8); link.CAN_RxCpltCallback(&f); ++tick;
}
void complete(Class_Board_Link& link, uint16_t seq) {
    for (uint8_t i=0; i<4; ++i) fragment(link, seq, i, 20.0f+i);
}
void send_tick() { ++tick; Send_Big_Yaw_PID_Telemetry_To_UpperBoard(); }
int main() {
    // The sender must freeze all four values before serializing them over 4 ms.
    motor_yaw.PID_Only_Angle = {9.75f, 8.25f};
    BoardLink_Big_Yaw_Control_World_Omega_Rad_S = 0.5f;
    BoardLink_Big_Yaw_Rate_Dps = 12.34f;
    send_tick();
    motor_yaw.PID_Only_Angle = {-20.0f, -30.0f};
    BoardLink_Big_Yaw_Control_World_Omega_Rad_S = -1;
    BoardLink_Big_Yaw_Rate_Dps = -70;
    for(int i=0; i<3; ++i) send_tick();
    assert(wire.size()==4);
    Class_Board_Link link;
    for (auto f : wire) { link.CAN_RxCpltCallback(&f); ++tick; }
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==1 && BoardLink_Debug_Info.Big_Yaw_PID_Valid);
    assert(near(BoardLink_Debug_Info.Big_Yaw_PID_Target_Deg,9.75f*57.2957795f));
    assert(near(BoardLink_Debug_Info.Big_Yaw_PID_Feedback_Deg,8.25f*57.2957795f));
    assert(near(BoardLink_Debug_Info.Big_Yaw_PID_Target_Dps,0.5f*57.2957795f));
    assert(near(BoardLink_Debug_Info.Big_Yaw_PID_Feedback_Dps,12.34f));
    for(int i=4; i<50; ++i) send_tick();
    wire.clear(); mailboxes=1;
    for(int i=0; i<50; ++i) send_tick();
    assert(wire.empty()); // Never consume the last mailbox reserved for control.
    mailboxes=3; BoardLink_Big_Yaw_Imu_Online=false;
    for(int i=0; i<50; ++i) send_tick();
    assert(wire.size()==4);
    for(auto f : wire) { link.CAN_RxCpltCallback(&f); ++tick; }
    assert(!BoardLink_Debug_Info.Big_Yaw_PID_Valid);

    // CAN routing, atomic publication, missing fragments and malformed packets.
    BoardLink_Debug_Info = DebugInfo{}; link = Class_Board_Link{};
    fragment(link, 10, 0, 20); fragment(link, 10, 1, 21); fragment(link, 10, 2, 22);
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==0);
    fragment(link, 10, 3, 23);
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==1);
    const auto published = BoardLink_Debug_Info.Last_Rx_Big_Yaw_PID_Tick;
    fragment(link, 11, 0, 999); fragment(link, 11, 2, 999); fragment(link, 11, 3, 999);
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==1 && BoardLink_Debug_Info.Big_Yaw_PID_Target_Deg==20);
    assert(BoardLink_Debug_Info.Last_Rx_Big_Yaw_PID_Tick==published);
    fragment(link, 12, 0, 999); fragment(link, 13, 1, 999); fragment(link, 13, 2, 999); fragment(link, 13, 3, 999);
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==1);
    fragment(link, 14, 0, 999); tick+=21; fragment(link, 14, 1, 999);
    fragment(link, 14, 2, 999); fragment(link, 14, 3, 999);
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==1);
    fragment(link, 15, 0, 999, 1, 7); fragment(link, 15, 1, 999); fragment(link, 15, 2, 999); fragment(link, 15, 3, 999);
    fragment(link, 16, 0, 999, 1, 8, 0x318);
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==1);
    fragment(link, 17, 9, 0); assert(!BoardLink_Debug_Info.Big_Yaw_PID_Valid);
    complete(link, 65535); complete(link, 0); // Sequence wrap is valid.
    assert(BoardLink_Debug_Info.Rx_Big_Yaw_PID_Count==3);
    fragment(link, 1, 0, std::numeric_limits<float>::infinity());
    assert(!BoardLink_Debug_Info.Big_Yaw_PID_Valid);
    complete(link, 2); fragment(link, 3, 0, 0, 0); assert(!BoardLink_Debug_Info.Big_Yaw_PID_Valid);
    tick=UINT32_MAX-2; complete(link, 4); // Millisecond tick wrap must remain valid.
    assert(BoardLink_Debug_Info.Big_Yaw_PID_Valid);

    // Snapshot order, units, wheel coasting feedback and telemetry staleness.
    Robot.Gimbal.Pitch_Motor.speed = {12,13};
    Robot.Gimbal.Pitch_Motor.Feedback_Current_Raw = 8192;
    // [Small-YAW STA 2026-11-26] I8~I11 use current controller signals, not PID object fields.
    Robot.Gimbal.yaw_target=30; Robot.Gimbal.yaw_feedback=31;
    Robot.Gimbal.yaw_target_speed=32; Robot.Gimbal.yaw_feedback_speed=33;
    Robot.Booster.Motor_Friction_Left.rpm=41; Robot.Booster.Motor_Friction_Right.rpm=43;
    Robot.DR16.status=DR16_Status_ENABLE; Robot.DR16.x=-0.375f;
    Robot.Booster.PID_Feeder={6.283185307f,99}; Robot.Booster.Motor_Feeder.omega=3.141592654f;
    complete(link, 5); User_Task_Debug_Output();
    const float expected[22]={10,11,12,13,20,21,22,23,30,31,32,33,40,41,42,43,721.25f,-0.375f,60,30,8192,10};
    assert(Vofa_Debug_Object.channels.size()==38);
    for(int i=0;i<22;++i) assert(near(Vofa_Debug_Object.channels[i],expected[i]));
    auto &sta = Robot.Gimbal.Pitch_Motor.sta;
    sta.reference_angle=1; sta.reference_speed=2; sta.error=3; sta.s=4; sta.q=5;
    sta.correction=6; sta.compensation=7; sta.feedforward=8; sta.requested=9;
    sta.flags=17; sta.dt=.002f;
    User_Task_Debug_Output();
    for(int i=22;i<=30;++i) assert(Vofa_Debug_Object.channels[i]==i-21);
    assert(Vofa_Debug_Object.channels[31]==-12000); // command distinct from feedback 8192
    assert(Vofa_Debug_Object.channels[32]==17);
    assert(Vofa_Debug_Object.channels[33]==static_cast<float>(tick & 0x00FFFFFF));
    assert(Vofa_Debug_Object.channels[34]==789 && Vofa_Debug_Object.channels[35]==456);
    assert(near(Vofa_Debug_Object.channels[36],.002f) && Vofa_Debug_Object.channels[37]==2);
    // [2026-11-13] Signed feedback raw/A conversion, including zero and int16 endpoints; command stays unrelated.
    const int16_t raw_cases[] = {-32768,-16384,0,3649,16384,32767};
    const float amp_cases[] = {-40,-20,0,4.454345703125f,20,39.998779296875f};
    for(int i=0;i<6;++i) {
        Robot.Gimbal.Pitch_Motor.Feedback_Current_Raw=raw_cases[i];
        User_Task_Debug_Output();
        assert(Vofa_Debug_Object.channels[20]==raw_cases[i]);
        assert(near(Vofa_Debug_Object.channels[21],amp_cases[i]));
    }
    // [2026-11-03] Feeder uses the external PID target and live driver feedback, converted from rad/s to output-shaft RPM.
    Robot.Booster.PID_Feeder.target=-3.141592654f; Robot.Booster.Motor_Feeder.omega=-1.570796327f;
    User_Task_Debug_Output();
    assert(near(Vofa_Debug_Object.channels[18],-30) && near(Vofa_Debug_Object.channels[19],-15));
    Robot.Booster.PID_Feeder=FakePID{}; Robot.Booster.Motor_Feeder.omega=1.047197551f;
    User_Task_Debug_Output();
    assert(Vofa_Debug_Object.channels[18]==0 && near(Vofa_Debug_Object.channels[19],10));
    // [2026-11-03] Continuous world angle must not wrap; stick observes the selected module before YAW sign/gating.
    Robot.Dual_Yaw.Gun_Yaw_Target_Total_Deg=-1081.5;
    Robot.VT13.status=VT13_Status_ENABLE; Robot.VT13.x=0.625f; User_Task_Debug_Output();
    assert(Vofa_Debug_Object.channels[16]==-1081.5f && Vofa_Debug_Object.channels[17]==0.625f);
    Robot.VT13.status=-1; Robot.DR16.status=-1; User_Task_Debug_Output();
    assert(std::isnan(Vofa_Debug_Object.channels[17]));
    Robot.DR16.status=DR16_Status_ENABLE; Robot.DR16.x=0; User_Task_Debug_Output();
    assert(Vofa_Debug_Object.channels[17]==0);
    Robot.Booster.Target_Friction_Left_Command=0;
    Robot.Booster.Motor_Friction_Left.rpm=17; User_Task_Debug_Output();
    assert(Vofa_Debug_Object.channels[12]==0 && Vofa_Debug_Object.channels[13]==17);
    tick=BoardLink_Debug_Info.Last_Rx_Big_Yaw_PID_Tick+100; User_Task_Debug_Output();
    assert(Vofa_Debug_Object.channels[4]==20);
    ++tick; User_Task_Debug_Output();
    for(int i=4;i<8;++i) assert(std::isnan(Vofa_Debug_Object.channels[i]));
    BoardLink_Debug_Info=DebugInfo{}; User_Task_Debug_Output();
    for(int i=4;i<8;++i) assert(std::isnan(Vofa_Debug_Object.channels[i]));
    std::puts("PASS: original 22 channels + 16 STA diagnostics, command vs feedback, CAN snapshots, timeout/tick wrap and remote selection.");
}
'''
    return preamble + production + checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", type=Path)
    args = parser.parse_args()
    bundled = Path(r"C:\Program Files\JetBrains\CLion 2026.1.1\bin\mingw\bin\g++.exe")
    compiler = args.compiler or (bundled if bundled.exists() else Path(shutil.which("g++") or "g++"))
    env = os.environ.copy()
    # Keep cc1plus and test executables on the same MinGW runtime DLLs as the chosen compiler.
    env["PATH"] = str(compiler.resolve().parent) + os.pathsep + env.get("PATH", "")
    with tempfile.TemporaryDirectory(prefix="multi_axis_telemetry_") as temp:
        folder = Path(temp)
        cpp = folder / "check.cpp"
        exe = folder / "check.exe"
        cpp.write_text(source(), encoding="utf-8")
        subprocess.run([str(compiler), "-std=c++17", "-O0",
                        "-I" + str(ROOT / "User_Files/1_Middlleware/2_Algorithm/STA"),
                        str(cpp), str(ROOT / "User_Files/1_Middlleware/2_Algorithm/STA/alg_linear_sta.cpp"),
                        "-o", str(exe)], check=True, env=env, timeout=60)
        subprocess.run([str(exe)], check=True, env=env, timeout=10)
        # Real DMA implementation also checks the expanded 38-channel capacity.
        vofa = folder / "vofa_check.exe"
        subprocess.run([
            str(compiler), "-std=c++17", "-O0", "-I" + str(ROOT / "tests/pitch_feedback/stubs"),
            "-I" + str(ROOT / "User_Files/2_Module/Vofa"),
            str(ROOT / "tests/pitch_feedback/vofa_test.cpp"),
            str(ROOT / "User_Files/2_Module/Vofa/mod_Vofa.cpp"), "-o", str(vofa),
        ], check=True, env=env, timeout=60)
        subprocess.run([str(vofa)], check=True, env=env, timeout=10)


if __name__ == "__main__":
    main()
