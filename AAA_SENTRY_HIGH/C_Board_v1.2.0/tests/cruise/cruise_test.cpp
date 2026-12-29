#include "rbt_dual_yaw_allocator.h"
#include "rbt_cruise_motion.h"
#include "big_yaw_velocity.h"
#include "mod_vision_usb_protocol.h"
#include "task_config.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

#include "alg_crc.h"

static bool near(double a, double b, double tolerance=1e-4) { return std::fabs(a-b)<tolerance; }
struct Fixture
{
    Class_Dual_Yaw_Allocator yaw;
    Struct_Dual_Yaw_Allocator_Input in;
    Fixture(float small=30.0f)
    {
        yaw.Init(-73,73);
        in.standby=false;
        in.big_yaw_imu_online=true;
        in.small_yaw_feedback_ready=true;
        in.small_yaw_control_synchronized=true;
        in.small_target_override_active=true;
        in.big_yaw_startup_zero_valid=true;
        in.big_yaw_coordinate_epoch=1;
        in.lower_state_online=true;
        in.lower_command_ack_recent=true;
        in.lower_state_status=0x1f;
        in.lower_command_ack_lag=0;
        in.lower_state_age_ms=0;
        in.small_yaw_feedback_deg=small;
        in.cruise_requested=true;
        step(); // Existing startup synchronization.
    }
    void step()
    {
        in.small_target_ack_seq=yaw.Synchronize_Count;
        yaw.Update(in);
    }
};

static void test_chassis_follow()
{
    Fixture f(-12.5f);
    f.in.cruise_requested=false;
    f.in.chassis_follow_requested=true;
    f.in.vision_target_valid=true;
    f.in.vision_gun_yaw_target_deg=63;
    for (int i=0; i<4000; ++i)
    {
        f.in.big_yaw_zeroed_total_deg+=0.18;
        f.in.big_yaw_zeroed_rate_dps=90;
        f.in.manual_yaw_input=i<2000 ? 1.0f : -1.0f;
        f.step();
        assert(f.yaw.Chassis_Follow_Active && f.yaw.Command_Tx_Mode==4);
        assert(f.yaw.Cruise_State==Dual_Yaw_Cruise_OFF && !f.yaw.Follow_Active);
        assert(near(f.yaw.Small_Yaw_Target_Deg,-12.5));
        assert(near(f.yaw.Small_Yaw_Relative_Feedforward_Dps,0));
        assert(near(f.yaw.Big_Yaw_Command_Tx_Rate_Dps,
                    f.in.manual_yaw_input*USER_TASK_CHASSIS_FOLLOW_TURN_DPS));
    }
    f.in.manual_yaw_input=0.03f;
    f.step();
    assert(near(f.yaw.Big_Yaw_Command_Tx_Rate_Dps,0));
    f.in.lower_command_ack_recent=false;
    f.step();
    assert(f.yaw.Command_Tx_Mode==1 && near(f.yaw.Big_Yaw_Command_Tx_Rate_Dps,0));
    f.in.lower_command_ack_recent=true;
    f.in.chassis_follow_requested=false;
    f.in.vision_target_valid=false;
    f.in.small_yaw_feedback_deg=9;
    f.step();
    assert(f.yaw.Command_Tx_Mode==1 && near(f.yaw.Small_Yaw_Target_Deg,9));
    f.in.standby=true;
    f.step();
    assert(f.yaw.Command_Tx_Mode==0);
    f.in.standby=false;
    f.in.chassis_follow_requested=true;
    f.step();
    f.step();
    assert(near(f.yaw.Small_Yaw_Target_Deg,9-USER_TASK_CHASSIS_FOLLOW_RETURN_DPS*.002));
    for(int i=0;i<500;++i) f.step();
    assert(near(f.yaw.Small_Yaw_Target_Deg,-12.5));
    f.yaw.Init(-73,73);
    f.in.small_yaw_feedback_ready=false;
    f.step();
    assert(!f.yaw.Startup_Small_Yaw_Valid);
    f.in.small_yaw_feedback_ready=true;
    f.step();
    assert(near(f.yaw.Startup_Small_Yaw_Deg,9));

    using namespace Big_Yaw_Velocity;
    for(float sign : {-1.0f,1.0f})
    {
        Relative_Hold joint;
        joint.Capture(false,0);
        joint.Capture(true,NAN);
        assert(!joint.captured);
        joint.Capture(true,sign*179*Deg_To_Rad);
        joint.Capture(true,0);
        float angle=-sign*179*Deg_To_Rad;
        assert(joint.Step(angle,.7f)*sign<0);
        for(int i=0;i<9000;++i)
        {
            const float rate=joint.Step(angle,.7f);
            assert(std::fabs(rate)<=60*Deg_To_Rad);
            angle=Relative_Hold::Wrap(angle+rate*.001f);
        }
        assert(std::fabs(Relative_Hold::Wrap(angle-joint.startup_rad))<.02f*Deg_To_Rad);
        joint.active=false;
        joint.Capture(true,0);
        assert(near(joint.startup_rad,sign*179*Deg_To_Rad));
        assert(std::fabs(joint.Step(0,.7f))<.001f);
    }
    std::puts("PASS: chassis follow, two turns, mode changes, startup latch, ACK loss and wrap");
}

int main()
{
    test_chassis_follow();
    Fixture f;
    f.step();
    assert(f.yaw.Cruise_State==Dual_Yaw_Cruise_ALIGN);
    assert(near(f.yaw.Big_Yaw_Target_Rate_Dps,200));
    assert(near(f.yaw.Big_Yaw_Target_Total_Deg,.4));
    assert(near(f.yaw.Gun_Yaw_Target_Total_Deg,30));
    assert(near(f.yaw.Small_Yaw_Target_Deg,30)); // No forced small-yaw return.
    assert(f.yaw.Command_Tx_Mode==2);
    f.in.small_yaw_feedback_deg=7;
    f.step();
    assert(f.yaw.Cruise_State==Dual_Yaw_Cruise_ALIGN); // Strictly less than 7.
    f.in.small_yaw_feedback_deg=6.999f;
    f.in.big_yaw_zeroed_rate_dps=-57.2958f;
    f.step();
    assert(f.yaw.Cruise_State==Dual_Yaw_Cruise_SCAN);
    assert(f.yaw.Command_Tx_Mode==3);
    // [2026-11-26] 扫描从实测6.999deg起步；世界等速要求相对速率 = 方向*86 - 大YAW实测速率。
    const float entry_relative_rate=static_cast<float>(f.yaw.Cruise_Small_Yaw_Direction)*
        USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS-f.yaw.Big_Yaw_Rate_Dps;
    assert(near(f.yaw.Small_Yaw_Target_Deg,6.999+entry_relative_rate*.002f));
    assert(near(f.yaw.Small_Yaw_Relative_Feedforward_Dps,entry_relative_rate,1e-3));
    const auto seq=f.yaw.Synchronize_Count;
    f.in.vision_target_valid=true;
    f.in.vision_gun_yaw_target_deg=20;
    f.step();
    assert(f.yaw.Cruise_State==Dual_Yaw_Cruise_OFF);
    assert(f.yaw.Command_Tx_Mode!=3);
    assert(f.yaw.Synchronize_Count==seq); // No extra takeover handshake.
    assert(f.yaw.Small_Yaw_Target_Deg>f.in.small_yaw_feedback_deg);
    assert(near(f.yaw.Big_Yaw_Target_Rate_Dps,0)); // Vision takes over on the existing chassis counter-rotation baseline.
    assert(!f.yaw.Follow_Braking);
    f.in.small_yaw_feedback_deg=20;
    f.in.vision_target_valid=false;
    f.step();
    assert(f.yaw.Cruise_State==Dual_Yaw_Cruise_ALIGN); // No added lost-target delay.
    assert(near(f.yaw.Big_Yaw_Target_Rate_Dps,200));
    f.in.vision_target_valid=true;
    f.in.vision_gun_yaw_target_deg=25;
    f.step();
    assert(f.yaw.Cruise_State==Dual_Yaw_Cruise_OFF); // Detection also interrupts alignment.

    Fixture negative(-30);
    negative.step();
    assert(near(negative.yaw.Big_Yaw_Target_Rate_Dps,-200));
    negative.in.small_yaw_feedback_deg=-7;
    negative.step();
    assert(negative.yaw.Cruise_State==Dual_Yaw_Cruise_ALIGN);
    negative.in.small_yaw_feedback_deg=-6.99f;
    negative.step();
    assert(negative.yaw.Command_Tx_Mode==3);
    negative.in.standby=true;
    negative.step();
    assert(negative.yaw.Cruise_State==Dual_Yaw_Cruise_OFF);
    assert(negative.yaw.Command_Tx_Mode==0); // Existing standby behavior preserved.

    Fixture manual;
    manual.in.cruise_requested=false;
    manual.in.vision_target_valid=true;
    manual.in.vision_gun_yaw_target_deg=40;
    manual.step();
    assert(manual.yaw.Cruise_State==Dual_Yaw_Cruise_OFF);
    assert(manual.yaw.Gun_Yaw_Target_Total_Deg>30); // Vision also works without cruise.
    Fixture zero(0);
    zero.step();
    assert(zero.yaw.Cruise_State==Dual_Yaw_Cruise_SCAN);
    zero.in.lower_command_ack_recent=false;
    zero.step();
    assert(zero.yaw.Command_Tx_Mode==1); // Existing handshake stays effective.
    zero.yaw.Init(-73,73);
    assert(zero.yaw.Cruise_State==Dual_Yaw_Cruise_OFF);

    /* [巡航小YAW世界等速摆动 2026-11-26]
     * 大YAW世界慢转约49deg/s；相对速率按“方向*86-大YAW实测速率”取，
     * 使两段枪口世界速度都约86deg/s；幅值仍±37deg，相对速度约37/135deg/s。 */
    Fixture sweep(0);
    sweep.in.big_yaw_zeroed_rate_dps=-48.8f;
    sweep.step();
    assert(sweep.yaw.Cruise_State==Dual_Yaw_Cruise_SCAN);
    const float sweep_big_rate=sweep.yaw.Big_Yaw_Rate_Dps;
    assert(std::fabs(sweep_big_rate)>1.0f); // 测试前提：大YAW确实在转。
    assert(!sweep.yaw.Cruise_Small_Yaw_World_Rate_Limited);
    assert(sweep.yaw.Cruise_Small_Yaw_Direction==-1); // 从顺着大YAW世界转向的慢段起步。
    float sweep_max=-1e9f, sweep_min=1e9f;
    float slow_rate_max=0.0f, fast_rate_min=0.0f;
    unsigned slow_cycles=0U, fast_cycles=0U;
    for(unsigned i=0;i<4000;++i)
    {
        sweep.in.small_yaw_feedback_deg=sweep.yaw.Small_Yaw_Target_Deg; // 机构精确跟随，专测目标轨迹。
        const int8_t direction_before=sweep.yaw.Cruise_Small_Yaw_Direction;
        sweep.step();
        const float target=sweep.yaw.Small_Yaw_Target_Deg;
        const float relative=sweep.yaw.Cruise_Small_Yaw_Sweep_Rate_Dps;
        assert(target<=USER_TASK_CRUISE_SMALL_YAW_SWEEP_DEG+1e-4f);
        assert(target>=-USER_TASK_CRUISE_SMALL_YAW_SWEEP_DEG-1e-4f);
        assert(sweep.yaw.Big_Yaw_Target_Total_Deg==sweep.yaw.Big_Yaw_Feedback_Total_Deg);
        assert(near(sweep.yaw.Big_Yaw_Target_Rate_Dps,0));
        assert(sweep.yaw.Command_Tx_Mode==3); // 大YAW仍由下板巡航模式维持原运动。
        const bool endpoint=(sweep.yaw.Cruise_Small_Yaw_Direction!=direction_before);
        if(!endpoint)
        {
            // 非端点周期：两段枪口世界速度都必须等于同一配置值，不再出现快慢差。
            const float expected_world_rate=(sweep.yaw.Cruise_Small_Yaw_Direction>0)?
                USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS:
                -USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS;
            assert(near(sweep_big_rate+relative,expected_world_rate,0.5));
            assert(near(sweep.yaw.Small_Yaw_Relative_Feedforward_Dps,relative,1e-3));
            if(std::fabs(relative)<60.0f)
            {
                ++slow_cycles;
                if(std::fabs(relative)>slow_rate_max) slow_rate_max=std::fabs(relative);
            }
            else
            {
                ++fast_cycles;
                if(fast_rate_min==0.0f || std::fabs(relative)<fast_rate_min)
                    fast_rate_min=std::fabs(relative);
            }
        }
        sweep_max=(target>sweep_max)?target:sweep_max;
        sweep_min=(target<sweep_min)?target:sweep_min;
    }
    assert(sweep_max>36.99f && sweep_min<-36.99f);
    assert(slow_cycles>0U && fast_cycles>0U);
    assert(slow_cycles>2U*fast_cycles && slow_cycles<5U*fast_cycles); // 时长比约3.6:1。
    assert(near(slow_rate_max,USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS-
                              std::fabs(sweep_big_rate),1.0)); // 慢段相对约37deg/s。
    assert(near(fast_rate_min,USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS+
                              std::fabs(sweep_big_rate),1.0)); // 快段相对约135deg/s。
    // 大YAW世界转速超过配置摆速时自动抬高，仍保持两段等速。
    Fixture limited(0);
    limited.in.big_yaw_zeroed_rate_dps=-120.0f;
    limited.step();
    assert(limited.yaw.Cruise_State==Dual_Yaw_Cruise_SCAN);
    assert(limited.yaw.Cruise_Small_Yaw_World_Rate_Limited);
    const float limited_world_rate=std::fabs(limited.yaw.Big_Yaw_Rate_Dps)+5.0f;
    assert(limited_world_rate>USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS);
    assert(near(limited.yaw.Big_Yaw_Rate_Dps+limited.yaw.Cruise_Small_Yaw_Sweep_Rate_Dps,
                (limited.yaw.Cruise_Small_Yaw_Direction>0)?limited_world_rate:-limited_world_rate,
                0.5));

    /* [巡航Pitch 0~-21deg 2026-11-26] 目标只在0~-21deg之间往返；从区间外
     * （例如抬头姿态）进入时先按同一速率收回，禁止单周期跳到端点。 */
    float pitch=20.0f; int8_t direction=1;
    unsigned approach_steps=0;
    while(pitch>0.0f && approach_steps<1000U)
    {
        const float previous=pitch;
        pitch=Cruise_Motion::Advance_Sweep(pitch,direction,USER_TASK_CRUISE_PITCH_RATE_DPS,.002f,
            USER_TASK_CRUISE_PITCH_BOTTOM_DEG,USER_TASK_CRUISE_PITCH_TOP_DEG);
        assert(std::fabs(pitch-previous)<=USER_TASK_CRUISE_PITCH_RATE_DPS*.002f+1e-4f);
        assert(direction==-1);
        ++approach_steps;
    }
    assert(pitch==USER_TASK_CRUISE_PITCH_TOP_DEG);
    assert(approach_steps>130U && approach_steps<145U); // 20deg/0.146deg≈137拍。
    unsigned upper_hits=0, lower_hits=0;
    for(unsigned i=0;i<10000;++i)
    {
        const float previous=pitch;
        pitch=Cruise_Motion::Advance_Sweep(pitch,direction,USER_TASK_CRUISE_PITCH_RATE_DPS,.002f,
            USER_TASK_CRUISE_PITCH_BOTTOM_DEG,USER_TASK_CRUISE_PITCH_TOP_DEG);
        assert(pitch>=USER_TASK_CRUISE_PITCH_BOTTOM_DEG-1e-4f);
        assert(pitch<=USER_TASK_CRUISE_PITCH_TOP_DEG+1e-4f);
        assert(std::fabs(pitch-previous)<=USER_TASK_CRUISE_PITCH_RATE_DPS*.002f+1e-4f);
        if(pitch==USER_TASK_CRUISE_PITCH_TOP_DEG) { assert(direction==-1); ++upper_hits; }
        if(pitch==USER_TASK_CRUISE_PITCH_BOTTOM_DEG) { assert(direction==1); ++lower_hits; }
    }
    assert(upper_hits>20 && lower_hits>20);
    // 区间外接近：方向立即指向区间，但一拍只走0.146deg。
    direction=1;
    assert(near(Cruise_Motion::Advance_Sweep(20.0f,direction,73.0f,.002f,-21.0f,0.0f),19.854f));
    assert(direction==-1);
    direction=-1;
    assert(near(Cruise_Motion::Advance_Sweep(-30.0f,direction,73.0f,.002f,-21.0f,0.0f),-29.854f));
    assert(direction==1);
    // 跨过端点时夹到端点并反向；正好在顶端时下一拍才向下。
    direction=1;
    assert(near(Cruise_Motion::Advance_Sweep(.05f,direction,73.0f,.002f,-21.0f,0.0f),0.0f));
    assert(direction==-1);
    assert(near(Cruise_Motion::Advance_Sweep(-20.95f,direction,73.0f,.002f,-21.0f,0.0f),-21.0f));
    assert(direction==1);
    direction=1;
    assert(near(Cruise_Motion::Advance_Sweep(0.0f,direction,73.0f,.002f,-21.0f,0.0f),0.0f));
    assert(direction==-1);

    for(float executed : {-2.0f,-.4f,0.0f,.7f,2.0f})
    {
        const float chassis=Big_Yaw_Velocity::Chassis_Command_In_Yaw_Frame(executed);
        const float relative=Big_Yaw_Velocity::Cruise_Relative_Rate(executed);
        // [2026-11-26] 与当前配套LOW一致：Cruise_Relative_Rate = -0.77 * chassis_frame。
        assert(near(relative,-.77f*chassis));
        assert(near(relative+chassis,.23f*chassis));
        assert(near(Big_Yaw_Velocity::Motor_Command(relative,0,-1,6.47f),-relative));
    }

    using namespace VisionUsbProtocol;
    StreamParser parser;
    uint8_t bytes[CommandLength]={};
    bytes[0]='S'; bytes[1]='P';
    // [2026-11-26] 当前协议Domain为0/1（Decode拒绝fire_mode>1），下面再单独验证2被拒绝。
    for(uint8_t fire_mode: {1,0,1,0})
    {
        bytes[2]=fire_mode;
        WriteFloat(bytes+3,.2f); WriteFloat(bytes+15,-.1f);
        CRCUtility::AppendCRC16(bytes,CommandLength);
        // [2026-11-26] 修复历史损坏的占位实参：Feed(data, length, now_ms)。
        parser.Feed(bytes, 7, 100U + fire_mode);
        parser.Feed(bytes + 7, CommandLength - 7, 100U + fire_mode);
        assert(parser.latest.fire_mode==fire_mode);
        assert(RequestsFire(parser.latest.fire_mode)==(fire_mode==1U));
    }
    bytes[2]=2;
    CRCUtility::AppendCRC16(bytes,CommandLength);
    Command invalid;
    assert(!Decode(bytes,invalid)); // fire domain is 0..1
    std::puts("PASS: alignment/scan/vision takeover/reacquisition, small-yaw sweep, pitch sweep, relative velocity and protocol");
}
