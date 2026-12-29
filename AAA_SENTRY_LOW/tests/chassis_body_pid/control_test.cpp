#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include "chassis_body_control.h"
#include "chassis_spin_ramp.h"
#include "chassis_wheel_feedback.h"

using float32_t = float;
#define PI 3.14159265358979323846f
template<class T> T Math_Abs(T x) { return std::fabs(x); }
template<class T> void Math_Constrain(T *x, T lo, T hi) { if (*x < lo) *x = lo; if (*x > hi) *x = hi; }
float arm_sin_f32(float x) { return std::sin(x); }
float arm_cos_f32(float x) { return std::cos(x); }
void arm_abs_f32(const float *x, float *y, unsigned n) { for (unsigned i=0;i<n;++i) y[i]=std::fabs(x[i]); }
static uint32_t tick = 100;
uint32_t HAL_GetTick() { return tick; }
void HAL_Delay(uint32_t delay) { tick += delay; }
int hcan2 = 0;
#include "pid_under_test.inc"

enum Enum_Motor_DJI_Control_Method { Motor_DJI_Control_Method_OMEGA, Motor_DJI_Control_Method_CURRENT };
enum Enum_Motor_DJI_Status { Motor_DJI_Status_DISABLE, Motor_DJI_Status_ENABLE };
struct Class_Motor_DJI_C620 {
    struct Rx { int32_t Total_Encoder=0; float Now_Omega=0; } rx;
    int Encoder_Num_Per_Round=8192;
    float target_omega=0, current=0, ff_current=0, ff_omega=0, sent_current=0, current_max=20;
    unsigned speed_pid_calls=0;
    Enum_Motor_DJI_Control_Method mode=Motor_DJI_Control_Method_OMEGA;
    float Get_Gearbox_Rate() { return 3591.0f/187; }
    Rx &Get_Rx_Data() { return rx; }
    float Get_Now_Omega() { return rx.Now_Omega; }
    float Get_Current_Max() { return current_max; }
    Enum_Motor_DJI_Status Get_Status() { return Motor_DJI_Status_ENABLE; }
    void Set_Control_Method(Enum_Motor_DJI_Control_Method m) { mode=m; }
    void Set_Target_Omega(float x) { target_omega=x; }
    void Set_Target_Current(float x) { current=x; }
    void Set_Feedforward_Current(float x) { ff_current=x; }
    void Set_Feedforward_Omega(float x) { ff_omega=x; }
    void TIM_100ms_Alive_PeriodElapsedCallback() {}
    void TIM_Calculate_PeriodElapsedCallback() {
        if(mode==Motor_DJI_Control_Method_OMEGA) ++speed_pid_calls;
        sent_current=current+ff_current;
        Math_Constrain(&sent_current,-current_max,current_max);
    }
};
struct Class_Motor_DM_Normal {};
struct Class_IMU {
    struct Data { float Yaw=0; } data;
    void Init(int*,int,float,float) {}
    void Set_Active_Mode(bool) {}
    Data Get_IMU_Data() const { return data; }
};
struct Class_Board_IMU {
    void RTOS_IMU_1ms_Sampling_Task() {}
    void RTOS_IMU_1ms_EKF_Callback() {}
};
#include "chassis_under_test.inc"

static bool near(float a,float b,float epsilon=2e-5f) { return std::fabs(a-b)<epsilon; }
struct Fixture {
    Chassis c;
    Class_Motor_DJI_C620 motors[4];
    Class_Motor_DM_Normal yaw;
    Fixture() {
        c.chassis_init(motors[0],motors[1],motors[2],motors[3],yaw);
        c.Set_Control_Enabled(true);
        c.Set_Big_Yaw_Frame_Feedback(0,0,true);
        c.Set_Big_Yaw_Frame_Target(0,0,0);
    }
    void measured(float f,float l,float w) {
        const float spin=.1617f*w;
        motors[0].rx.Now_Omega=(-l+spin)/.077f;
        motors[1].rx.Now_Omega=(l+spin)/.077f;
        motors[2].rx.Now_Omega=(f+spin)/.077f;
        motors[3].rx.Now_Omega=(-f+spin)/.077f;
    }
    void step(bool refresh=true) {
        ++tick;
        if(refresh) for(unsigned i=0;i<4;++i) c.Notify_Wheel_Feedback(i,tick);
        c.TIM_1ms_Calculate_PeriodElapsedCallback();
        for(unsigned i=0;i<4;++i) {
            assert(motors[i].mode==Motor_DJI_Control_Method_CURRENT);
            assert(motors[i].speed_pid_calls==0);
            assert(std::isfinite(motors[i].sent_current));
            assert(std::fabs(motors[i].sent_current)<=20.00001f);
            assert(near(motors[i].current,c.Chassis_Wheel_Command_Current_A[i]));
            assert(std::fabs(motors[i].target_omega)*.077f<=5.00001f);
        }
    }
    void zero() {
        for(auto &m:motors) assert(m.sent_current==0 && m.current==0 && m.target_omega==0 && m.ff_current==0);
        assert(c.Chassis_Body_Output_Forward_Mps==0 && c.Chassis_Body_Output_Left_Mps==0);
        assert(c.Chassis_Body_Output_Wz_Rad_S==0 && c.Chassis_Current_Allocation_Scale==0);
    }
};

int main() {
    const float nan=std::numeric_limits<float>::quiet_NaN();
    const float inf=std::numeric_limits<float>::infinity();
    { // 单轴阶跃：目标到1m/s需要271个1ms周期；第一周期即计算新PID输出。
        Fixture f; f.c.Set_Big_Yaw_Frame_Target(1,0,0); f.step();
        assert(near(f.c.Chassis_Body_Output_Forward_Mps,.0037f));
        assert(f.motors[2].sent_current>0); // 参数可调，但第一周期必须使用新整车PID输出。
        assert(near(f.motors[3].sent_current,-f.motors[2].sent_current));
        assert(f.motors[0].sent_current==0 && f.motors[1].sent_current==0);
        for(int i=1;i<270;++i) f.step();
        assert(f.c.Chassis_Body_Output_Forward_Mps<1);
        f.step(); assert(f.c.Chassis_Body_Output_Forward_Mps==1);
        // 1000m/s²减速：1m/s目标在一个1ms周期归零，但仍运行PID输出制动电流。
        f.measured(1.8f,0,0); f.c.Set_Big_Yaw_Frame_Target(0,0,0); f.step();
        assert(f.c.Chassis_Body_Output_Forward_Mps==0);
        assert(f.motors[2].sent_current<0);
        f.step();
        assert(f.c.Chassis_Body_Output_Forward_Mps==0 && f.motors[2].sent_current<0);
        f.measured(0,0,0); f.step(); f.step(); assert(near(f.motors[2].sent_current,0));
    }
    std::cout<<"PASS: production current mode, same-cycle PID, 3.7 acceleration / 1000 deceleration\n";
    { // 正反向均保留起步限制；斜向合成减速度不放大，混合指令不能瞬间加速新轴。
        float f=4,l=0;
        for(int i=0;i<4;++i) {
            assert(Chassis_Body_Control::Step_Translation(f,l,0,0,3.7f,1000,.001f));
            assert(near(f,3.0f-i));
        }
        f=-2;l=0;
        assert(Chassis_Body_Control::Step_Translation(f,l,2,0,3.7f,1000,.001f));assert(f==-1);
        assert(Chassis_Body_Control::Step_Translation(f,l,2,0,3.7f,1000,.001f));assert(f==0);
        assert(Chassis_Body_Control::Step_Translation(f,l,2,0,3.7f,1000,.001f));assert(near(f,.0037f));
        f=2;l=0;
        assert(Chassis_Body_Control::Step_Translation(f,l,-2,0,3.7f,1000,.001f));assert(f==1);
        assert(Chassis_Body_Control::Step_Translation(f,l,-2,0,3.7f,1000,.001f));assert(f==0);
        assert(Chassis_Body_Control::Step_Translation(f,l,-2,0,3.7f,1000,.001f));assert(near(f,-.0037f));
        f=3;l=4;
        for(int i=0;i<5;++i) {
            assert(Chassis_Body_Control::Step_Translation(f,l,0,0,3.7f,1000,.001f));
            assert(near(std::hypot(f,l),4.0f-i));
        }
        f=1;l=0;
        assert(Chassis_Body_Control::Step_Translation(f,l,.5f,1,3.7f,1000,.001f));assert(f==.5f && l==0);
        assert(Chassis_Body_Control::Step_Translation(f,l,.5f,1,3.7f,1000,.001f));assert(f==.5f && near(l,.0037f));
        assert(!Chassis_Body_Control::Step_Translation(f,l,0,0,3.7f,nan,.001f));assert(f==0 && l==0);
    }
    { // 45度合成斜坡与90度坐标变换。
        Fixture f; f.c.Set_Big_Yaw_Frame_Feedback(PI/4,0,true);
        f.c.Set_Big_Yaw_Frame_Target(1,0,0); f.step();
        assert(near(std::hypot(f.c.Chassis_Body_Output_Forward_Mps,f.c.Chassis_Body_Output_Left_Mps),.0037f));
        assert(f.motors[0].current<0 && f.motors[1].current>0 && f.motors[2].current>0 && f.motors[3].current<0);
        Fixture g; g.c.Set_Big_Yaw_Frame_Feedback(PI/2,0,true); g.c.Set_Big_Yaw_Frame_Target(1,0,0); g.step();
        assert(near(g.c.Chassis_Body_Output_Forward_Mps,0));
        assert(near(g.c.Chassis_Body_Output_Left_Mps,.0037f));
        Fixture h; h.c.Set_Control_Target(1,0,0,false); h.step();
        assert(near(h.c.Chassis_Body_Output_Left_Mps,-.0037f));
        assert(h.motors[0].current>0 && h.motors[1].current<0);
    }
    { // 旋转分配同号；小陀螺斜坡仍使用原有角加速度参数。
        Fixture f; f.c.Set_Rotation_Ramp_Enabled(true); f.c.Set_Big_Yaw_Frame_Target(0,0,3.7f); f.step();
        assert(near(f.c.Chassis_Body_Output_Wz_Rad_S,PI*.001f));
        for(auto &m:f.motors) assert(m.current>0 && near(m.current,f.motors[0].current));
    }
    std::cout<<"PASS: 45/90 degree frames, legacy axes, wheel signs and spin ramp\n";
    { // 混合旋转和反向：速度增大阶段仍受3.7限制，速度减小阶段允许1000。
        Fixture f;
        for(int i=0;i<6500;++i) {
            float a=0,b=0,w=0;
            if(i<1500) a=5;
            else if(i<3000) {a=-5;b=3;w=25;}
            else if(i<4500) {a=5;b=-5;w=-25;}
            f.c.Set_Big_Yaw_Frame_Target(a,b,w);
            const float oldf=f.c.Chassis_Body_Output_Forward_Mps, oldl=f.c.Chassis_Body_Output_Left_Mps;
            f.step();
            const float nf=f.c.Chassis_Body_Output_Forward_Mps,nl=f.c.Chassis_Body_Output_Left_Mps;
            const float change=std::hypot(nf-oldf,nl-oldl);
            if(std::hypot(nf,nl)>std::hypot(oldf,oldl)+1e-6f) assert(change<=.003701f);
            else assert(change<=1.000001f);
        }
        assert(near(f.c.Chassis_Body_Output_Forward_Mps,0) && near(f.c.Chassis_Body_Output_Left_Mps,0));
        f.c.Set_Big_Yaw_Frame_Target(5,0,0);
        for(int i=0;i<1400;++i) f.step();
        assert(near(f.motors[2].sent_current,20) && near(f.motors[3].sent_current,-20));
        assert(f.c.Chassis_Current_Allocation_Scale<1);
    }
    { // 限幅必须保持四轮比例，不能分别削顶。
        float limits[4]={20,15,10,20}, currents[4],scale;
        assert(Chassis_Body_Control::Allocate_Currents(3,1,2,.077f,.1617f,limits,currents,scale));
        const float raw[4]={(-1+2*.1617f)/.077f,(1+2*.1617f)/.077f,
                            (3+2*.1617f)/.077f,(-3+2*.1617f)/.077f};
        for(unsigned i=0;i<4;++i) {assert(std::fabs(currents[i])<=limits[i]+1e-5f);assert(near(currents[i]/raw[i],scale));}
        limits[1]=nan;
        assert(!Chassis_Body_Control::Allocate_Currents(3,1,2,.077f,.1617f,limits,currents,scale));
        for(float x:currents) assert(x==0);
    }
    std::cout<<"PASS: combined motion, reversal, wheel-speed bounds and proportional current limiting\n";
    { // 失能清除旧电流和前馈；恢复从零规划，不继承先前目标。
        Fixture f; f.c.Set_Big_Yaw_Frame_Target(2,0,0);
        for(int i=0;i<200;++i) f.step();
        f.motors[0].ff_current=3; f.c.Set_Control_Enabled(false); f.step(); f.zero();
        f.c.Set_Control_Enabled(true); f.step();
        assert(near(f.c.Chassis_Body_Output_Forward_Mps,.0037f));
        tick+=51; f.step(false); f.zero(); assert(!f.c.Chassis_Wheel_Feedback_Valid);
        f.step(); assert(near(f.c.Chassis_Body_Output_Forward_Mps,.0037f));
        f.motors[0].rx.Now_Omega=nan; f.step(); f.zero();
        f.measured(0,0,0); f.step();
        f.c.Set_Big_Yaw_Frame_Feedback(0,0,false); f.step(); f.zero();
        f.c.Set_Big_Yaw_Frame_Feedback(nan,0,true); f.step(); f.zero();
        f.c.Set_Big_Yaw_Frame_Feedback(0,inf,true); f.step(); f.zero();
        f.c.Set_Big_Yaw_Frame_Feedback(0,0,true); f.c.Set_Big_Yaw_Frame_Target(nan,0,0); f.step(); f.zero();
        f.c.Set_Big_Yaw_Frame_Target(1,0,0); tick=0xFFFFFFFEU; f.step(); f.step(); f.step();
        assert(f.c.Chassis_Wheel_Feedback_Valid);
    }
    { // 没有收到四轮反馈时，即使有非零请求也不能输出电流。
        Fixture f; f.c.Set_Big_Yaw_Frame_Target(1,0,0); f.step(false); f.zero();
    }
    { // 整车PID只响应整车反馈；四轮冗余模态在解算中抵消。
        Fixture f,g;
        f.c.Set_Big_Yaw_Frame_Target(1,0,0); g.c.Set_Big_Yaw_Frame_Target(1,0,0);
        f.measured(.2f,.1f,.3f); g.measured(.2f,.1f,.3f);
        g.motors[0].rx.Now_Omega+=1;g.motors[1].rx.Now_Omega+=1;
        g.motors[2].rx.Now_Omega-=1;g.motors[3].rx.Now_Omega-=1;
        f.step();g.step();
        for(unsigned i=0;i<4;++i) assert(near(f.motors[i].current,g.motors[i].current));
    }
    std::cout<<"PASS: disable/recovery, stale and invalid feedback, frame faults, timestamp wrap and body feedback\n";
}
