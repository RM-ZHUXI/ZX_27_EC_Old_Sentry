#include "mod_nuc_navigation.h"
#include "mod_vision_usb_protocol.h"
#include "main.h"

void Class_NUC_Navigation::Reset()
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Have_Frame = false;
    Online = false;
    Vx_Mps = 0.0f;
    Vy_Mps = 0.0f;
    Vz_Rad_S = 0.0f;
    Last_Rx_Tick = 0U;
    Data_Age_Ms = 0xFFFFFFFFU;
    __set_PRIMASK(irq);
}

bool Class_NUC_Navigation::Publish(float vx, float vy, float vz, uint32_t tick)
{
    // 复用 IEEE-754 位检查，避免 Release 的 -Ofast 消除非有限值判定。
    using VisionUsbProtocol::Finite;
    if (!Finite(vx) || !Finite(vy) || !Finite(vz) ||
        std::fabs(vx) > NUC_NAVIGATION_MAX_LINEAR_MPS ||
        std::fabs(vy) > NUC_NAVIGATION_MAX_LINEAR_MPS ||
        std::fabs(vz) > NUC_NAVIGATION_MAX_ANGULAR_RAD_S)
    {
        ++Value_Error_Count;
        return false;
    }

    // CRC 和数值检查均在临界区外，仅保护一组速度和同帧时间戳。
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Vx_Mps = vx;
    Vy_Mps = vy;
    Vz_Rad_S = vz;
    Last_Rx_Tick = tick;
    Have_Frame = true;
    ++Valid_Frame_Count;
    __set_PRIMASK(irq);
    return true;
}

bool Class_NUC_Navigation::Read_Snapshot(Struct_NUC_Navigation_Snapshot *snapshot,
                                         uint32_t timeout_ms)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Data_Age_Ms = Have_Frame ? HAL_GetTick() - Last_Rx_Tick : 0xFFFFFFFFU;
    Online = Have_Frame && Data_Age_Ms <= timeout_ms;
    const bool valid = Online && snapshot != nullptr;
    if (valid)
    {
        snapshot->vx_mps = Vx_Mps;
        snapshot->vy_mps = Vy_Mps;
        snapshot->big_yaw_rate_rad_s = Vz_Rad_S;
        snapshot->last_rx_tick = Last_Rx_Tick;
    }
    __set_PRIMASK(irq);
    return valid;
}
