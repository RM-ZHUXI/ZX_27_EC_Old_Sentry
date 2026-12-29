"""Host checks. Compile the real allocator and extract real RC/fire routing with hardware stubs.
Usage: python run_tests.py --high-root <C_Board_v1.2.0> --low-root <AAA_SENTRY_LOW> --build <dir>
"""
from pathlib import Path
import argparse, re, subprocess, os, shutil
p=argparse.ArgumentParser()
p.add_argument('--high-root',type=Path,required=True)
p.add_argument('--low-root',type=Path,required=True)
p.add_argument('--build',type=Path,required=True)
p.add_argument('--cxx',default='g++')
a=p.parse_args()
a.cxx=shutil.which(a.cxx) or a.cxx
os.environ['PATH']=str(Path(a.cxx).parent)+os.pathsep+os.environ.get('PATH','')
h=a.high_root.resolve()/'User_Files'; l=a.low_root.resolve()/'Soilder/User_File'
a.build.mkdir(parents=True,exist_ok=True)
g=h/'3_Robot/Gimbal'; config=h/'5_Task'; crc=h/'1_Middlleware/2_Algorithm/CRC'
def run(args): subprocess.run([str(x) for x in args],check=True)
exe=(a.build/'cruise_test.exe').resolve()
run([a.cxx,'-std=c++14','-Wall','-Wextra','-O2','-static','-I'+str(g),'-I'+str(config),
     '-I'+str(crc),'-I'+str(h/'2_Module/Vision_USB'),'-I'+str(l/'4_Interaction'),
     Path(__file__).with_name('cruise_test.cpp'),g/'rbt_dual_yaw_allocator.cpp',crc/'alg_crc.cpp','-o',exe])
run([exe])

robot=(h/'4_Interaction/ita_robot.cpp').read_text(encoding='utf-8-sig')
booster=(h/'3_Robot/Booster/rbt_booster.cpp').read_text(encoding='utf-8-sig')
def between(s,start,end): return s[s.index(start):s.index(end,s.index(start))]
status=between(robot,'void Class_Robot::Status_Control()', 'void Class_Robot::Gimbal_Control()')
fire=between(robot,'void Class_Robot::Booster_Control()', 'void Class_Robot::Handle_Standby_Gimbal_State()')
selection=between(booster,'    const float wheel_input_clamped =', '    const float error_right =')
# Assert real routing order and no hidden constant cruise speed in LOW.
gimbal=(g/'rbt_gimbal.cpp').read_text(encoding='utf-8-sig')
target=between(gimbal,'void Class_Gimbal::Update_Target_From_Input()', 'void Class_Gimbal::Update_Output_For_PC()')
assert target.index('if (AutoAim_Enable && AutoAim_Received)') < target.index('if (Cruise_Pitch_Enable)')
assert 'const uint8_t vision_mode = 1U;' in robot
assert 'input.cruise_requested = USER_TASK_S1_UP_CRUISE &&' in robot
assert 'Cruise_Pitch_Enable = Dual_Yaw.Cruise_State == Dual_Yaw_Cruise_SCAN' in robot
low=(l/'4_Interaction/ita_robot.cpp').read_text(encoding='utf-8-sig')
assert 'Big_Yaw_Velocity::Cruise_Relative_Rate(body_wz)' in low
assert 'const float body_wz = Robot::chassis.Chassis_Body_Output_Wz_Rad_S;' in low
assert low.index('chassis.TIM_1ms_Calculate_PeriodElapsedCallback();') < low.index('    Update_Big_Yaw_Control_1ms();')
# [2026-11-26] 与当前配套LOW同步：自转3.7rad/s、巡航相对速度系数0.77（旧版本为2.0/0.5）。
spin=(l/'3_Chariot/1_Module/Chassis/crt_chassis.h').read_text(encoding='utf-8-sig')
assert re.search(r'USER_CHASSIS_SPIN_CCW_WZ_RAD_S\s+\(3\.7f\)',spin)
ratio=(l/'4_Interaction/big_yaw_velocity.h').read_text(encoding='utf-8-sig')
assert re.search(r'return\s+-0\.77f\s*\*\s*Chassis_Command_In_Yaw_Frame',ratio)

source=r'''
#include "task_config.h"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
enum {DR16_Status_ENABLE=1,DR16_Switch_Status_UP=1,DR16_Switch_Status_MIDDLE=3,DR16_Switch_Status_DOWN=2};
enum {RC_CONTROL_MODE,KEY_CONTROL_MODE};
enum {BoardLink_Chassis_Mode_MANUAL,BoardLink_Chassis_Mode_SPIN_CCW,BoardLink_Chassis_Mode_NAVIGATION,BoardLink_Chassis_Mode_CHASSIS_FOLLOW};
enum {SHOOT_OFF,SHOOT_ON,DROP_OUT};
struct Remote {int status=1,left=1,right=1; float wheel=0;
int Get_Status(){return status;} int Get_Left_Switch(){return left;} int Get_Right_Switch(){return right;}
float Get_Wheel(){return wheel;}};
struct MockBooster {
bool Fire_Insurance=false,Feeder_Locked=true,Algorithm_Fire_Request=false; int Shoot_Flag=0;
void Update_Fire_Delay_Detection(bool) {}
float Feeder_Wheel_Input=0,Feeder_Wheel_Filtered=0,Feeder_Wheel_Filter_Alpha=1;
float Target_Feeder=0,Shoot_Frequency=10,Feeder_Wheel_Threshold=.5f,Feeder_Forward_Sign=-1;
int Friction_Enable_Delay_Count=20,feeder_delay_cycles=10;
static float Clamp_Float(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
void calculate() {
 if (!Fire_Insurance) {Target_Feeder=0;return;}
@SELECTION@
}};
struct Class_Robot {
Remote DR16; MockBooster Booster;
bool Standby_Mode=false,Fire_Insurance=false,AutoAim_User_Enable=false,AutoAim_Flag=false;
bool Algorithm_Fire_Allowed=false;
bool AutoAim_Pause_Last_Pressed=false,Keymouse_Friction_Last_Pressed=false,NUC_AutoFire_User_Enable=false;
bool Cached_AutoAim_Valid=true;
int Robot_Control_Flag=0,Chassis_Control_Mode=0,Shoot_Flag=0,Cached_AutoAim_Fire_Flag=0;
void Status_Control(); void Booster_Control();
// Inputs are decoded requests after the SP or V2 cache, not raw protocol bytes.
void frame(bool target, bool request) {
    Cached_AutoAim_Valid=target;
    Cached_AutoAim_Fire_Flag=request?SHOOT_ON:SHOOT_OFF;
    Status_Control(); Booster_Control(); Booster.calculate();
}
};
@STATUS@
@FIRE@
int main(){
Class_Robot r;
const bool aim = USER_TASK_ENABLE_USB_AUTOAIM;
for(int left:{1,2,3}) for(int right:{1,2,3}) {
 r.DR16.left=left; r.DR16.right=right;
 const int chassis = left==1 ? BoardLink_Chassis_Mode_SPIN_CCW :
    left==2 ? BoardLink_Chassis_Mode_NAVIGATION :
    USER_TASK_S1_MIDDLE_CHASSIS_FOLLOW ? BoardLink_Chassis_Mode_CHASSIS_FOLLOW : BoardLink_Chassis_Mode_MANUAL;
 r.frame(false,false);
 assert(r.Chassis_Control_Mode==chassis && !r.AutoAim_Flag && !r.Standby_Mode);
 assert(!r.Booster.Algorithm_Fire_Request);
 r.frame(true,false);
 assert(r.Chassis_Control_Mode==chassis && r.AutoAim_Flag==aim && r.AutoAim_User_Enable==aim);
 assert(r.Booster.Fire_Insurance==(right!=1));
 assert(r.Booster.Feeder_Locked==(right!=3));
 assert(r.Booster.Target_Feeder==0);
 r.frame(true,true);
 assert(r.Chassis_Control_Mode==chassis && r.AutoAim_Flag==aim);
 assert(r.Booster.Algorithm_Fire_Request==(aim && right==2));
 assert((r.Booster.Target_Feeder!=0)==(aim && right==2));
 r.frame(false,false);
 assert(!r.AutoAim_Flag && !r.Booster.Algorithm_Fire_Request && r.Booster.Target_Feeder==0);
}
r.DR16.left=1; r.DR16.right=3; r.DR16.wheel=1;
r.frame(true,true); assert(!r.Booster.Algorithm_Fire_Request && r.Booster.Target_Feeder==-10);
r.DR16.right=2; // Wheel locked in algorithm-only position.
r.frame(true,false); assert(r.Booster.Target_Feeder==0);
r.Booster.Friction_Enable_Delay_Count=0;
r.frame(true,true); assert(r.Booster.Target_Feeder==0);
r.Booster.Friction_Enable_Delay_Count=20;
r.frame(true,true); assert(r.Booster.Target_Feeder==(aim ? 10 : 0));
r.DR16.status=0; r.frame(true,true);
assert(r.Standby_Mode && !r.AutoAim_Flag && !r.Booster.Algorithm_Fire_Request);
assert(r.Booster.Target_Feeder==0 && r.Chassis_Control_Mode==BoardLink_Chassis_Mode_MANUAL);
std::puts("PASS: all RC switch combinations, algorithm/manual fire ownership, release and existing standby");
}
'''.replace('@SELECTION@',selection).replace('@STATUS@',status).replace('@FIRE@',fire)
source='#include <initializer_list>\n'+source
cpp=a.build/'routing_test.cpp'; cpp.write_text(source,encoding='utf-8')
for mode,macro,middle in ((0,1,1),(1,1,1),(2,1,1),(1,0,1),(1,1,0),(1,0,0)):
 exe=(a.build/f'routing_{mode}_{macro}_{middle}.exe').resolve()
 run([a.cxx,'-std=c++14','-O2','-static','-I'+str(config),f'-DUSER_TASK_USB_MODE={mode}',
      f'-DUSER_TASK_S1_UP_CRUISE={macro}',f'-DUSER_TASK_S1_MIDDLE_CHASSIS_FOLLOW={middle}',cpp,'-o',exe])
 run([exe])
print('PASS: three USB configurations and all S1 UP/MIDDLE switch configurations')
