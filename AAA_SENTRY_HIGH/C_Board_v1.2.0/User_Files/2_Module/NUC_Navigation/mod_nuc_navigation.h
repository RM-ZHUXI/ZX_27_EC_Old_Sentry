#ifndef MOD_NUC_NAVIGATION_H
#define MOD_NUC_NAVIGATION_H

#include <cstdint>

// V2 0x0402，线速度以大 YAW 为参考系。沿用原接收范围及 rad/s 单位。
constexpr float NUC_NAVIGATION_MAX_LINEAR_MPS = 5.0f;
constexpr float NUC_NAVIGATION_MAX_ANGULAR_RAD_S = 3.0f;

struct Struct_NUC_Navigation_Snapshot
{
    float vx_mps = 0.0f;
    float vy_mps = 0.0f;
    float big_yaw_rate_rad_s = 0.0f; // USB vz，大 YAW 角速度，不能写入底盘自转指令
    uint32_t last_rx_tick = 0U;
};

class Class_NUC_Navigation
{
public:
    void Reset();
    bool Publish(float vx, float vy, float vz, uint32_t tick);
    bool Read_Snapshot(Struct_NUC_Navigation_Snapshot *snapshot, uint32_t timeout_ms);

    // 调试器观测。帧头、命令码和 CRC 统计由共享的 NUC_Communication 维护。
    volatile float Vx_Mps = 0.0f;
    volatile float Vy_Mps = 0.0f;
    volatile float Vz_Rad_S = 0.0f; // 大 YAW 角速度
    volatile uint32_t Valid_Frame_Count = 0U;
    volatile uint32_t Value_Error_Count = 0U;
    volatile uint32_t Last_Rx_Tick = 0U;
    volatile uint32_t Data_Age_Ms = 0xFFFFFFFFU;
    volatile bool Online = false;

private:
    bool Have_Frame = false;
};

#endif
