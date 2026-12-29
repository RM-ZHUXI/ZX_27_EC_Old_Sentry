"""[2026-12-26] Host checks of production gimbal/chassis telemetry; no motor execution."""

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
    header = (LINK / "ita_board_link.h").read_text(encoding="utf-8-sig")
    upper = (LINK / "ita_board_link.cpp").read_text(encoding="utf-8-sig")
    lower = (LOW / "4_Interaction/ita_robot.cpp").read_text(encoding="utf-8-sig")
    task = (ROOT / "User_Files/5_Task/task_config.cpp").read_text(encoding="utf-8-sig")
    packet = block(header, "struct Struct_BoardLink_Slave_To_Master_Chassis_Twist")
    assert packet == block(lower, "struct Struct_BoardLink_Slave_To_Master_Chassis_Twist")
    callback = (ROOT / "User_Files/5_Task/task_callback.cpp").read_text(encoding="utf-8-sig")
    assert "case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST:" in callback
    assert "    Send_Chassis_Twist_Telemetry_To_UpperBoard();" in lower
    ids = dict(re.findall(r"#define (BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_\w+)\s+(0x[0-9A-Fa-f]+U)", header))
    assert ids["BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST"] == "0x319U"
    assert "BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST = 0x319U" in lower
    pending = "\n".join(re.findall(r"^    (?:float|uint16_t|uint8_t|uint32_t) Chassis_Twist_Pending_[^;]+;", header, re.M))
    debug = "\n".join(re.findall(r"^    (?:float|uint32_t|bool) (?:Chassis_Twist_\w+|Rx_Chassis_Twist_Count|Last_Rx_Chassis_Twist_Tick)[^;]+;", header, re.M))
    cpp = r"""
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>
#include <cstdio>
#define USER_TASK_DEBUG_PITCH_FEEDBACK_ONLY 1
#define USER_TASK_ENABLE_VOFA_DEBUG 1
static uint32_t tick=1000, irq_mask=0, mailboxes=3;
uint32_t HAL_GetTick() { return tick; }
uint32_t __get_PRIMASK() { return irq_mask; }
void __disable_irq() { irq_mask=1; }
void __set_PRIMASK(uint32_t v) { irq_mask=v; }
struct Struct_CAN_Rx_Buffer {
    struct { uint32_t StdId=0, DLC=0; } Header;
    uint8_t Data[8]={};
};
int hcan2;
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(void*) { return mailboxes; }
static std::vector<Struct_CAN_Rx_Buffer> wire;
uint8_t CAN_Send_Data(void*, uint16_t id, uint8_t* data, uint16_t size) {
    assert(size==8); Struct_CAN_Rx_Buffer f; f.Header.StdId=id; f.Header.DLC=size;
    std::memcpy(f.Data,data,size); wire.push_back(f); return 0;
}
struct FakeChassis {
    float Chassis_Body_Output_Forward_Mps=1, Chassis_Body_Feedback_Forward_Mps=2;
    float Chassis_Body_Output_Left_Mps=3, Chassis_Body_Feedback_Left_Mps=4;
    float Chassis_Body_Output_Wz_Rad_S=5, Chassis_Body_Feedback_Wz_Rad_S=6;
    bool Chassis_Wheel_Feedback_Valid=true;
};
struct FakePitch {
    float Get_Control_Speed_Target() const { return 12; }
    float Get_Control_Speed_Feedback() const { return 13; }
};
struct FakeGimbal {
    FakePitch Pitch_Motor;
    float Get_Target_Pitch() const { return 10; }
    float Get_Debug_Pitch_Feedback_Deg() const { return 11; }
    float Get_Target_Yaw() const { return 14; }
    float Get_Debug_Yaw_Feedback_Deg() const { return 15; }
};
struct Robot { static FakeChassis chassis; FakeGimbal Gimbal; } Robot;
FakeChassis Robot::chassis;
struct mod_Vofa {
    static constexpr int Max_Channels=52;
    std::vector<float> channels;
    void TrySendData(const float* v,int n) { assert(irq_mask==0); channels.assign(v,v+n); }
} Vofa_Debug_Object;
"""
    cpp += "\n".join("constexpr uint16_t "+k+" = "+v+";" for k,v in ids.items())
    cpp += "\n#pragma pack(push,1)\n"+packet+";\n#pragma pack(pop)\n"
    cpp += 'static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Chassis_Twist)==8,"packet");\n'
    for name,size in [("Referee_Base",6),("Big_Yaw_State",8),("Bullet_Speed",4),("Big_Yaw_PID",8)]:
        cpp += f"struct Struct_BoardLink_Slave_To_Master_{name} {{ uint8_t data[{size}]; }};\n"
    cpp += "struct DebugInfo {\n"+debug+"\n} BoardLink_Debug_Info;\n"
    cpp += "class Class_Board_Link { public:\n"+pending+r"""
    void Update_Chassis_Twist_Frame(const uint8_t*);
    void CAN_RxCpltCallback(Struct_CAN_Rx_Buffer*);
    void Update_Big_Yaw_PID_Frame(const uint8_t*) {}
    void Update_Referee_From_Base_Frame(const uint8_t*) {}
    void Update_Big_Yaw_State_Frame(const uint8_t*) {}
    void Update_Bullet_Speed_Frame(const uint8_t*) {}
};
"""
    for text,signature in [
        (lower,"static void Send_Chassis_Twist_Telemetry_To_UpperBoard()"),
        (upper,"void Class_Board_Link::Update_Chassis_Twist_Frame("),
        (upper,"void Class_Board_Link::CAN_RxCpltCallback("),
        (task,"static void User_Task_Debug_Output()")]:
        cpp += block(text,signature)+"\n"
    cpp += r"""
void send_tick() { ++tick; Send_Chassis_Twist_Telemetry_To_UpperBoard(); }
void fragment(Class_Board_Link& link,uint16_t seq,uint8_t i,float v,uint8_t valid=1,uint32_t dlc=8) {
    Struct_BoardLink_Slave_To_Master_Chassis_Twist p{v,seq,i,valid};
    Struct_CAN_Rx_Buffer f; f.Header.StdId=0x319; f.Header.DLC=dlc;
    std::memcpy(f.Data,&p,8); link.CAN_RxCpltCallback(&f); ++tick;
}
void complete(Class_Board_Link& link,uint16_t seq) {
    for(uint8_t i=0;i<6;++i) fragment(link,seq,i,20+i);
}
void missing() { User_Task_Debug_Output(); for(int i=6;i<12;++i) assert(std::isnan(Vofa_Debug_Object.channels[i])); }
int main() {
    Class_Board_Link link;
    missing();
    // Actual lower sender freezes six values; changing sources during fragmentation must not mix samples.
    for(int i=0;i<8;++i) send_tick();
    Robot::chassis.Chassis_Body_Output_Forward_Mps=-100;
    for(int i=0;i<5;++i) send_tick();
    assert(wire.size()==6);
    for(auto f:wire) { link.CAN_RxCpltCallback(&f); ++tick; }
    assert(BoardLink_Debug_Info.Chassis_Twist_Valid && BoardLink_Debug_Info.Rx_Chassis_Twist_Count==1);
    User_Task_Debug_Output();
    const float expected[12]={10,11,12,13,14,15,1,2,3,4,5,6};
    assert(Vofa_Debug_Object.channels.size()==12);
    for(int i=0;i<12;++i) assert(Vofa_Debug_Object.channels[i]==expected[i]);
    // Missing/mixed/late fragments, malformed DLC and duplicate fragments cannot publish a partial group.
    auto count=BoardLink_Debug_Info.Rx_Chassis_Twist_Count;
    fragment(link,2,0,99); fragment(link,2,1,99); fragment(link,2,1,99);
    for(int i=3;i<6;++i) fragment(link,2,i,99);
    assert(BoardLink_Debug_Info.Rx_Chassis_Twist_Count==count);
    fragment(link,3,0,99); for(int i=1;i<6;++i) fragment(link,4,i,99);
    assert(BoardLink_Debug_Info.Rx_Chassis_Twist_Count==count);
    fragment(link,5,0,99); tick+=21; for(int i=1;i<6;++i) fragment(link,5,i,99);
    fragment(link,6,0,99,1,7); for(int i=1;i<6;++i) fragment(link,6,i,99);
    assert(BoardLink_Debug_Info.Rx_Chassis_Twist_Count==count);
    complete(link,65535); complete(link,0);
    assert(BoardLink_Debug_Info.Rx_Chassis_Twist_Count==count+2);
    tick=BoardLink_Debug_Info.Last_Rx_Chassis_Twist_Tick+100; User_Task_Debug_Output();
    assert(Vofa_Debug_Object.channels[6]==20); ++tick; missing();
    fragment(link,7,9,0); assert(!BoardLink_Debug_Info.Chassis_Twist_Valid); missing();
    complete(link,8); fragment(link,9,0,std::numeric_limits<float>::infinity()); missing();
    complete(link,10); fragment(link,11,0,0,0); missing();
    tick=UINT32_MAX-2; complete(link,12); User_Task_Debug_Output();
    assert(BoardLink_Debug_Info.Chassis_Twist_Valid && Vofa_Debug_Object.channels[6]==20);
    // Backpressure reserves one mailbox. Invalid wheel feedback is explicitly sent invalid.
    wire.clear(); mailboxes=1; for(int i=0;i<40;++i) send_tick(); assert(wire.empty());
    mailboxes=3; Robot::chassis.Chassis_Wheel_Feedback_Valid=false;
    for(int i=0;i<20;++i) send_tick(); assert(wire.size()==6);
    for(auto f:wire) link.CAN_RxCpltCallback(&f);
    assert(!BoardLink_Debug_Info.Chassis_Twist_Valid); missing();
    wire.clear(); Robot::chassis.Chassis_Wheel_Feedback_Valid=true;
    Robot::chassis.Chassis_Body_Feedback_Wz_Rad_S=std::numeric_limits<float>::quiet_NaN();
    for(int i=0;i<20;++i) send_tick();
    for(auto f:wire) link.CAN_RxCpltCallback(&f);
    assert(!BoardLink_Debug_Info.Chassis_Twist_Valid);
    std::puts("PASS: 12-channel order/units/sources; coherent six-fragment chassis snapshot; mailbox reservation; loss/sequence/DLC/timeout/invalid/wrap checks.");
}
"""
    return cpp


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
