"""Run production V2 parser and 0x314 packing without USB, CAN or actuators."""
from pathlib import Path
import os
import shutil
import subprocess

root = Path(__file__).resolve().parents[2]
src = root / "User_Files"
test = Path(__file__).resolve().parent
out = root / "build/usb_v2_verify/host"
out.mkdir(exist_ok=True, parents=True)
cxx = Path(shutil.which("g++") or "g++")
env = os.environ.copy()
env["PATH"] = str(cxx.parent) + os.pathsep + env["PATH"]

# Like tests/cruise, exercise the actual board-link method with hardware stubs.
board = (src / "4_Interaction/ita_board_link.cpp").read_text(encoding="utf-8-sig")
header = (src / "4_Interaction/ita_board_link.h").read_text(encoding="utf-8-sig")


def section(text, start, end):
    i = text.index(start)
    return text[i:text.index(end, i)]


bridge = r"""
#include "main.h"
#include "mod_nuc_navigation.h"
#include "task_config.h"
#include <cstring>
#include <cassert>
#include <cstdio>
#include <initializer_list>
@MODES@
@FRAME@
@CLAMP@
static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Nav)==8, "0x314 DLC");
uint32_t tick = 0;
uint32_t HAL_GetTick() { return tick; }
enum { VT13_Mode_Switch_C=0, DR16_Status_ENABLE=1 };
struct Remote {
    int status = DR16_Status_ENABLE;
    int Get_Status() const { return status; }
};
struct Class_Board_Link {
    Class_NUC_Navigation *NUC_Navigation;
    Remote *DR16;
    int Resolved_Robot_Status = 1;
    int Resolved_Chassis_Mode = BoardLink_Chassis_Mode_NAVIGATION;
    void Build_Nav_Frame(Struct_BoardLink_Master_To_Slave_Nav *);
};
struct { bool NUC_Source_Online, NUC_Control_Request; uint32_t NUC_Data_Age_Ms; } BoardLink_Debug_Info;
@BUILD@
int main() {
    Class_NUC_Navigation nav;
    Remote remote;
    Class_Board_Link board{&nav, &remote};
    Struct_BoardLink_Master_To_Slave_Nav f{};
    board.Build_Nav_Frame(&f);
    assert(f.status == 6 && f.vx_mmps == 0 && f.vy_mmps == 0 && f.vz_mradps == 0);
    for(float rate: {-2.f, 0.f, 2.f}) {
        assert(nav.Publish(1.25f, -2.5f, rate, tick));
        board.Build_Nav_Frame(&f);
        assert(f.status == 7 && f.vx_mmps == -1250 && f.vy_mmps == 2500 && f.vz_mradps == 0);
    }
    for(int mode: {0,1}) {
        board.Resolved_Chassis_Mode = mode;
        board.Build_Nav_Frame(&f);
        assert(f.status == 5);
    }
    board.Resolved_Chassis_Mode = 2;
    remote.status = 0;
    board.Build_Nav_Frame(&f);
    assert(f.status == 5);
    remote.status = 1;
    tick += 101;
    board.Build_Nav_Frame(&f);
    assert(f.status == 6 && f.vx_mmps == 0 && f.vy_mmps == 0 && f.vz_mradps == 0);
    std::puts("PASS: 0x314 layout, signs, no chassis spin from vz, ownership and timeout");
}
"""
bridge = bridge.replace("@MODES@", section(header, "enum Enum_BoardLink_Chassis_Mode", "#pragma pack"))
bridge = bridge.replace("@FRAME@", section(header, "enum Enum_BoardLink_Nav_Status",
                                          "/* [双YAW板间协议"))
bridge = bridge.replace("@CLAMP@", section(board, "static inline int16_t BoardLink_Clamp_I16",
                                          "static inline uint8_t BoardLink_DR16"))
bridge = bridge.replace("@BUILD@", section(board, "void Class_Board_Link::Build_Nav_Frame(",
                                          "void Class_Board_Link::Send_Control_Frame("))
(out / "board_test.cpp").write_text(bridge, encoding="utf-8")
nav = src / "2_Module/NUC_Navigation"
comm = src / "2_Module/NUC_Communication"
crc = src / "1_Middlleware/2_Algorithm/CRC"
includes = (test / "stubs", src / "5_Task", src / "2_Module/Vision_USB", nav, comm, crc)
common = [cxx, "-std=c++14", "-Ofast", "-static", "-Wall", "-Wextra", "-Werror",
          *("-I" + str(path) for path in includes), nav / "mod_nuc_navigation.cpp"]
for name, mode, files in [
    ("nav", 0, [test / "no_checksum_test.cpp", comm / "mod_nuc_communication.cpp", crc / "alg_crc.cpp"]),
    ("fusion", 2, [test / "no_checksum_test.cpp", comm / "mod_nuc_communication.cpp", crc / "alg_crc.cpp"]),
    ("board", 0, [out / "board_test.cpp"]),
]:
    exe = out / (name + ".exe")
    subprocess.run([*common, f"-DUSER_TASK_USB_MODE={mode}", *files, "-o", exe], check=True, env=env)
    subprocess.run([exe], check=True, env=env)
