#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include "chassis_spin_ramp.h"
#include "chassis_wheel_feedback.h"
#include "big_yaw_velocity.h"
#include "chassis_uart1_telemetry.h"

static bool near(float a, float b) { return std::fabs(a - b) < 0.00001f; }
static uint32_t tick = 0;
uint32_t HAL_GetTick() { return tick; }
constexpr int HAL_UART_STATE_READY = 0;
constexpr uint8_t HAL_OK = 0;
struct UART_HandleTypeDef { int gState = HAL_UART_STATE_READY; } huart1;
constexpr uint32_t SystemCoreClock = 168000000U;
struct Counter { uint32_t CYCCNT = 0; } counter;
static Counter *DWT = &counter;
struct Class_Board_IMU {
    float body[3] = {}, nav[3] = {}, norm = 9.81f, dt = 0;
    const float *Get_MotionAccel_b() const { return body; }
    const float *Get_MotionAccel_n() const { return nav; }
    float Get_AccelNorm() const { return norm; }
    void Set_EKF_Dt(float value) { dt = value; }
    void Update() {}
    void RTOS_IMU_1ms_EKF_Callback();
};
#include "imu_tick_under_test.inc"
namespace Robot {
struct Chassis {
    Class_Board_IMU m_IMU_Board;
    float Chassis_Wheel_Command_Current_A[4] = {1, -2, 3, -4};
    uint32_t m_wheel_feedback_tick[4] = {};
    uint8_t m_wheel_feedback_seen = 0x0fU;
#include "wheel_fresh_under_test.inc"
} chassis;
}
static uint32_t irq_mask = 0;
uint32_t __get_PRIMASK() { return irq_mask; }
void __disable_irq() { irq_mask = 1; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
struct Class_Motor_DJI_C620 {
    float amps, omega;
    float Get_Now_Current() const { assert(irq_mask); return amps; }
    float Get_Now_Omega() const { assert(irq_mask); return omega; }
} motor_x_p{1.25f, -11}, motor_x_m{-2.5f, 22}, motor_y_p{3.75f, -33}, motor_y_m{-4.5f, 44};
static bool reject_dma = false;
static unsigned sends = 0;
static uint8_t *dma_buffer = nullptr;
static uint8_t transmitted[256];
static uint16_t transmitted_length = 0;
uint8_t UART_Send_Data(UART_HandleTypeDef *uart, uint8_t *data, uint16_t size) {
    assert(irq_mask == 0);
    assert(uart == &huart1 && size > 0 && size <= sizeof(transmitted));
    if (reject_dma) return 1;
    std::memset(transmitted, 0, sizeof(transmitted));
    dma_buffer = data;
    std::memcpy(transmitted, data, size);
    transmitted_length = size;
    ++sends;
    uart->gState = 1;
    return HAL_OK;
}
// The test runner extracts this function verbatim from the production source.
#include "telemetry_sender_under_test.inc"

int main() {
    constexpr float pi = 3.14159265358979323846f;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    float speed = 0;
    unsigned cycles = 0;
    do {
        const float next = Chassis_Spin_Ramp::Step(speed, 1.5f, true, pi, pi, .001f);
        assert(next >= speed && next <= 1.5f && next - speed <= pi * .001f + 1e-6f);
        speed = next;
        ++cycles;
    } while (speed < 1.5f && cycles < 1000);
    assert(cycles == 478 && speed == 1.5f);
    for (unsigned i = 0; i < cycles; ++i)
        speed = Chassis_Spin_Ramp::Step(speed, 0, true, pi, pi, .001f);
    assert(speed == 0);
    assert(Chassis_Spin_Ramp::Step(1.5f, 0, false, pi, pi, .001f) == 0);
    assert(Chassis_Spin_Ramp::Step(1.5f, -2, false, pi, pi, .001f) == -2);
    assert(near(Chassis_Spin_Ramp::Step(.001f, -1, true, pi, pi, .001f), 0));
    assert(Chassis_Spin_Ramp::Step(0, -1, true, pi, pi, .001f) < 0);
    assert(Chassis_Spin_Ramp::Step(1, nan, true, pi, pi, .001f) == 0);
    assert(Chassis_Spin_Ramp::Step(1, 2, true, 0, pi, .001f) == 0);
    assert(near(Chassis_Spin_Ramp::Step(nan, 1, true, pi, pi, .001f), pi * .001f));
    std::cout << "PASS: ramp start/exit/reversal, immediate safety stop, navigation bypass\n";

    // Translation cancels in the four-wheel rotation estimate, in either direction.
    for (float wz : {-1.5f, 0.0f, 1.5f}) {
        const float r = .076f, R = .25f, x = -.4f, y = .8f;
        const float wheel[4] = {(x+wz*R)/r, (-x+wz*R)/r, (y+wz*R)/r, (-y+wz*R)/r};
        const bool valid[4] = {true,true,true,true};
        float forward = 0, left = 0, estimate = 0;
        assert(Chassis_Wheel_Feedback::Estimate_Body_Twist(
            wheel, valid, r, R, forward, left, estimate));
        assert(near(forward, y) && near(left, -x) && near(estimate, wz));
        float legacy_wz = 0;
        assert(Chassis_Wheel_Feedback::Estimate_Body_Wz(wheel, valid, r, R, legacy_wz));
        assert(near(legacy_wz, estimate));
        const float chassis_yaw = Big_Yaw_Velocity::Chassis_Command_In_Yaw_Frame(estimate);
        const float ff = Big_Yaw_Velocity::Wheel_Feedforward_Target(true, chassis_yaw, 1, 6.5f);
        assert(near(ff, chassis_yaw));
        assert(Big_Yaw_Velocity::Update_Wheel_Feedforward(ff, true, false) == ff);
        const float relative = .2f - ff;
        assert(near(relative + chassis_yaw, .2f));
    }
    {
        const float wheel[4] = {1,2,3,4};
        const bool stale[4] = {true,false,true,true};
        float forward = 7, left = 8, wz = 9;
        assert(!Chassis_Wheel_Feedback::Estimate_Body_Twist(
            wheel, stale, .076f, .25f, forward, left, wz));
        assert(forward == 0 && left == 0 && wz == 0);
    }
    assert(Big_Yaw_Velocity::Update_Wheel_Feedforward(-3, true, false) == -3);
    assert(Big_Yaw_Velocity::Update_Wheel_Feedforward(3, true, false) == 3);
    assert(Big_Yaw_Velocity::Update_Wheel_Feedforward(3, false, false) == 0);
    assert(Big_Yaw_Velocity::Update_Wheel_Feedforward(3, true, true) == 0);
    assert(Big_Yaw_Velocity::Update_Wheel_Feedforward(nan, true, false) == 0);
    assert(Big_Yaw_Velocity::Motor_Command(6, -2, -1, 6.5f) == -6.5f);
    assert(near(Big_Yaw_Velocity::Cruise_Relative_Rate(1.5f), 1.5f*.77f));
    std::cout << "PASS: wheel estimate, unity immediate compensation, world/relative sign and limit\n";


    using namespace Chassis_UART1_Telemetry;
    auto &imu = Robot::chassis.m_IMU_Board;
    counter.CYCCNT = UINT32_MAX - 83999U;
    imu.RTOS_IMU_1ms_EKF_Callback();
    assert(near(imu.dt, .001f));
    counter.CYCCNT = 84000U;
    imu.RTOS_IMU_1ms_EKF_Callback();
    assert(near(imu.dt, .001f));
    counter.CYCCNT += 252000U;
    imu.RTOS_IMU_1ms_EKF_Callback();
    assert(near(imu.dt, .0015f));

    Frame frame;
    char line[Line_Capacity];
    frame.timestamp_ms = UINT32_MAX;
    for (float &v : frame.values) v = -9999.0f;
    const uint16_t length = Encode(line, sizeof(line), frame);
    assert(length + 1U == sizeof(line));
    assert(std::strncmp(line, "4294967295,", 11) == 0);
    assert(Encode(line, length, frame) == 0);
    frame.values[0] = 10000;
    assert(Encode(line, sizeof(line), frame) == 0);
    std::cout << "PASS: IMU tick wrap, FireWater size and bounds\n";

    const auto send = [](uint32_t now) { tick = now; Send_Chassis_UART1_Telemetry(); };
    const auto expect = [](const char *text) {
        assert(transmitted_length == std::strlen(text));
        assert(std::memcmp(transmitted, text, transmitted_length) == 0);
    };
    static_assert(Channel_Count == 18 && Period_Ms == 20, "USART1 layout");
    assert(length * 10U * 1000U <= Period_Ms * 115200U);
    auto &chassis = Robot::chassis;
    imu.nav[0] = 6; imu.nav[1] = -8;
    send(19); assert(sends == 0);
    imu.body[0] = -3; imu.body[1] = 0; imu.body[2] = 4;
    imu.nav[0] = 3; imu.nav[1] = 4;
    send(20); assert(sends == 1);
    expect("20,-3.000,0.000,4.000,5.000,10.000,"
           "1.000,-2.000,3.000,-4.000,1.250,-2.500,3.750,-4.500,-11.000,22.000,-33.000,44.000\n");
    imu.nav[0] = 0; imu.nav[1] = -7;
    send(40);
    assert(sends == 1 && std::memcmp(dma_buffer, transmitted, transmitted_length) == 0);
    huart1.gState = HAL_UART_STATE_READY;
    imu.nav[1] = 0; imu.nav[2] = 2;
    imu.body[0] = 0; imu.body[2] = -2;
    reject_dma = true;
    send(60); assert(sends == 1);
    reject_dma = false;
    send(79); assert(sends == 1);
    for (auto &t : chassis.m_wheel_feedback_tick) t = 30;
    chassis.m_wheel_feedback_tick[2] = 29; // only 202 exceeds 50 ms
    send(80); assert(sends == 2);
    expect("80,0.000,0.000,-2.000,0.000,7.000,"
           "1.000,-2.000,3.000,-4.000,1.250,-2.500,nan,-4.500,-11.000,22.000,nan,44.000\n");
    huart1.gState = HAL_UART_STATE_READY;
    imu.norm = 0;
    chassis.m_wheel_feedback_seen = 0x0dU; // 203 never seen
    for (auto &t : chassis.m_wheel_feedback_tick) t = 100;
    send(100);
    expect("100,nan,nan,nan,nan,nan,"
           "1.000,-2.000,3.000,-4.000,1.250,nan,3.750,-4.500,-11.000,nan,-33.000,44.000\n");
    huart1.gState = HAL_UART_STATE_READY;
    imu.norm = 9.81f; imu.nav[0] = nan;
    chassis.m_wheel_feedback_seen = 0;
    for (auto &v : chassis.Chassis_Wheel_Command_Current_A) v = 0;
    send(120);
    expect("120,nan,nan,nan,nan,nan,0.000,0.000,0.000,0.000,nan,nan,nan,nan,nan,nan,nan,nan\n");
    huart1.gState = HAL_UART_STATE_READY;
    imu.body[2] = imu.nav[2] = imu.nav[0] = 0;
    chassis.m_wheel_feedback_seen = 0x0fU;
    for (auto &t : chassis.m_wheel_feedback_tick) t = UINT32_MAX - 14U;
    send(UINT32_MAX-14U); assert(sends == 5);
    huart1.gState = HAL_UART_STATE_READY;
    send(4); assert(sends == 5);
    send(5); assert(sends == 6);
    expect("5,0.000,0.000,0.000,0.000,0.000,"
           "0.000,0.000,0.000,0.000,1.250,-2.500,3.750,-4.500,-11.000,22.000,-33.000,44.000\n");
    std::cout << "PASS: IMU, peak, DMA busy/retry, tick wrap, 18 fields, wheel order and timeout\n";
}
