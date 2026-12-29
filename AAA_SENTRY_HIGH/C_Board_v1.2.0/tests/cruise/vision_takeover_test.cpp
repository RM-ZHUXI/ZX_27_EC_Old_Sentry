#include "rbt_dual_yaw_allocator.h"
#include "big_yaw_velocity.h"
#include "task_config.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

static bool near(double a, double b, double eps = 1e-4) {
    return std::fabs(a - b) < eps;
}

struct Fixture {
    Class_Dual_Yaw_Allocator yaw;
    Struct_Dual_Yaw_Allocator_Input in;
    explicit Fixture(float small = 0.0f) {
        yaw.Init(-73.0f, 73.0f);
        in.standby = false;
        in.big_yaw_imu_online = true;
        in.small_yaw_feedback_ready = true;
        in.small_yaw_control_synchronized = true;
        in.small_target_override_active = true;
        in.big_yaw_startup_zero_valid = true;
        in.big_yaw_coordinate_epoch = 1;
        in.lower_state_online = true;
        in.lower_command_ack_recent = true;
        in.lower_state_status = 0x1f;
        in.lower_command_ack_lag = 0;
        in.lower_state_age_ms = 0;
        in.small_yaw_feedback_deg = small;
        in.cruise_requested = true;
        step();
    }
    void step() {
        in.small_target_ack_seq = yaw.Synchronize_Count;
        yaw.Update(in);
    }
};

int main() {
    // First visual cycle: discard both signs of measured cruise velocity.
    // World target stays at current feedback; small yaw starts aiming immediately.
    for (float rate : {-300.0f, -61.87944f, 0.0f, 61.87944f, 300.0f}) {
        for (float target : {-20.0f, 0.0f, 20.0f}) {
            Fixture f;
            f.in.big_yaw_zeroed_rate_dps = rate;
            f.step();
            assert(f.yaw.Cruise_State == Dual_Yaw_Cruise_SCAN);
            assert(f.yaw.Command_Tx_Mode == 3);
            const auto sync = f.yaw.Synchronize_Count;
            f.in.vision_target_valid = true;
            f.in.vision_gun_yaw_target_deg = target;
            f.step();
            assert(f.yaw.Cruise_State == Dual_Yaw_Cruise_OFF);
            assert(f.yaw.Synchronize_Count == sync);
            assert(!f.yaw.Follow_Braking && !f.yaw.Follow_Active);
            assert(near(f.yaw.Big_Yaw_Target_Rate_Dps, 0));
            assert(near(f.yaw.Big_Yaw_Target_Total_Deg, 0));
            assert(f.yaw.Command_Tx_Mode == 1);
            assert(near(f.yaw.Small_Yaw_Target_Deg, target > 0 ? 1 : target < 0 ? -1 : 0));
            // LOW retains this compensation during CRUISE. Exercise its real
            // helpers with zero world allocation: full counter-rotation, once.
            for (float body : {-4.0f, -1.7f, 0.0f, 2.3f, 4.0f}) {
                const float chassis = Big_Yaw_Velocity::Chassis_Command_In_Yaw_Frame(body);
                const float target_ff = Big_Yaw_Velocity::Spin_Feedforward_Target(true, chassis, 1, 6.47f);
                const float ff = Big_Yaw_Velocity::Slew_Rate(chassis, target_ff, .005f);
                const float command = Big_Yaw_Velocity::Motor_Command(0, ff, -1, 6.47f);
                assert(near(ff, chassis));
                assert(near(command, -body));
            }
        }
    }

    // Far visual demand: the normal allocator later starts following from zero,
    // and its world speed is added to the chassis baseline, including saturation.
    for (float direction : {-1.0f, 1.0f}) {
        Fixture f;
        f.in.big_yaw_zeroed_rate_dps = -direction * 120.0f;
        f.step();
        f.in.vision_target_valid = true;
        f.in.vision_gun_yaw_target_deg = direction * 70.0;
        bool followed = false;
        for (int i = 0; i < 60; ++i) {
            f.step();
            if (f.yaw.Follow_Active) {
                assert(near(f.yaw.Big_Yaw_Target_Rate_Dps, direction * 3.0));
                assert(f.yaw.Command_Tx_Mode == 2);
                const float world = (f.yaw.Big_Yaw_Target_Rate_Dps +
                    .5f * static_cast<float>(f.yaw.Big_Yaw_Target_Total_Deg)) * Big_Yaw_Velocity::Deg_To_Rad;
                for (float body : {-4.0f, 4.0f}) {
                    const float cmd = Big_Yaw_Velocity::Motor_Command(world,
                        Big_Yaw_Velocity::Chassis_Command_In_Yaw_Frame(body), -1, 6.47f);
                    assert(near(cmd, -(body + world)));
                }
                followed = true;
                break;
            }
        }
        assert(followed);
    }
    assert(near(Big_Yaw_Velocity::Motor_Command(6, -4, -1, 6.47f), -6.47f));

    // Visual takeover also interrupts ALIGN without inheriting its velocity.
    Fixture align(30);
    align.in.big_yaw_zeroed_rate_dps = 100;
    align.step();
    assert(align.yaw.Cruise_State == Dual_Yaw_Cruise_ALIGN);
    align.in.vision_target_valid = true;
    align.in.vision_gun_yaw_target_deg = 40;
    align.step();
    assert(near(align.yaw.Big_Yaw_Target_Rate_Dps, 0));
    assert(!align.yaw.Follow_Braking);

    // Manual cruise exit keeps the old braking behavior.
    for (float rate : {-60.0f, 60.0f}) {
        Fixture manual;
        manual.in.big_yaw_zeroed_rate_dps = rate;
        manual.step();
        manual.in.cruise_requested = false;
        manual.step();
        assert(manual.yaw.Follow_Braking);
        assert(near(manual.yaw.Big_Yaw_Target_Rate_Dps, rate > 0 ? 54 : -54));
    }

    // No safety/handshake bypass; loss and reacquisition use the same new policy.
    Fixture ack;
    ack.step();
    ack.in.vision_target_valid = true;
    ack.in.vision_gun_yaw_target_deg = 20;
    ack.in.lower_command_ack_recent = false;
    ack.step();
    assert(ack.yaw.Command_Tx_Mode == 1);
    assert(near(ack.yaw.Big_Yaw_Command_Tx_Rate_Dps, 0));
    Fixture stopped;
    stopped.step();
    stopped.in.vision_target_valid = true;
    stopped.in.standby = true;
    stopped.step();
    assert(stopped.yaw.Command_Tx_Mode == 0);
    Fixture reacquire;
    reacquire.step();
    for (int i = 0; i < 2; ++i) {
        reacquire.in.vision_target_valid = true;
        reacquire.in.vision_gun_yaw_target_deg = 20;
        reacquire.step();
        assert(!reacquire.yaw.Follow_Braking);
        assert(near(reacquire.yaw.Big_Yaw_Target_Rate_Dps, 0));
        reacquire.in.vision_target_valid = false;
        reacquire.step();
        assert(reacquire.yaw.Cruise_State == Dual_Yaw_Cruise_SCAN);
    }
    std::puts("PASS: visual takeover, counter-rotation plus allocation, follow in both directions, ALIGN, manual exit, ACK/standby, reacquisition.");
}
