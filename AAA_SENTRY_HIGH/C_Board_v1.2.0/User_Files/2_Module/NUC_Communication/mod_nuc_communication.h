#ifndef MOD_NUC_COMMUNICATION_H
#define MOD_NUC_COMMUNICATION_H

#include "mod_nuc_navigation.h"

// V2 mode 与旧 SP 的 fire_mode 分开保存，避免将 mode=1 当作发射请求。
struct Struct_NUC_Aim_Command
{
    uint8_t mode = 0U;
    float yaw = 0.0f;
    float yaw_vel = 0.0f;
    float yaw_acc = 0.0f;
    float pitch = 0.0f;
    float pitch_vel = 0.0f;
    float pitch_acc = 0.0f;

    bool Requests_Control() const { return mode == 1U || mode == 2U; }
    bool Requests_Fire() const { return mode == 2U; }
};

// 导航与整合模式共用同一个 CDC 字节流窗口。旧 SP 模式不注册该入口。
class Class_NUC_Communication
{
public:
    void Init(Class_NUC_Navigation &navigation);
    void Reset();
    void Receive(const uint8_t *data, uint32_t length);
    bool Read_Aim(Struct_NUC_Aim_Command &cmd, uint32_t now, uint32_t timeout_ms,
                  uint32_t &rx_tick) const;

    uint32_t USB_Byte_Count = 0U;
    uint32_t Unknown_Command_Count = 0U;
    uint32_t CRC_Error_Count = 0U;
    uint32_t Partial_Timeout_Count = 0U;
    uint32_t Ignored_Aim_Count = 0U;
    uint32_t Aim_Valid_Count = 0U;
    uint32_t Aim_Value_Error_Count = 0U;
    uint32_t Aim_Last_Rx_Tick = 0U;

private:
    static constexpr uint16_t Nav_Command = 0x0402U;
    static constexpr uint16_t Aim_Command = 0x0401U;
    static constexpr uint8_t Nav_Length = 17U;
    static constexpr uint8_t Aim_Length = 30U;
    static constexpr uint32_t Partial_Timeout_Ms = 80U; // 仅限制未完成的帧，不刷新业务时间

    Class_NUC_Navigation *Navigation = nullptr;
    Struct_NUC_Aim_Command Aim{};
    bool Have_Aim = false;
    uint8_t Buffer[Aim_Length] = {};
    uint8_t Size = 0U;
    uint32_t Last_Byte_Tick = 0U;

    void Consume(uint8_t count);
    void Dispatch_Aim(uint32_t now);
};

extern "C" void NUC_V2_USB_Rx(const uint8_t *data, uint32_t length);
extern "C" void NUC_V2_USB_Reset(void);

#endif
