#include "mod_nuc_communication.h"
#include "mod_vision_usb_protocol.h"
#include "task_config.h"
#include "main.h"

namespace
{
Class_NUC_Communication *Active = nullptr;
}

void Class_NUC_Communication::Init(Class_NUC_Navigation &navigation)
{
    Navigation = &navigation;
    Reset();
    Active = this;
}

void Class_NUC_Communication::Reset()
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Size = 0U;
    Have_Aim = false;
    Aim = {};
    Aim_Last_Rx_Tick = 0U;
    if (Navigation != nullptr) Navigation->Reset();
    __set_PRIMASK(irq);
}

void Class_NUC_Communication::Consume(uint8_t count)
{
    Size -= count;
    if (Size != 0U) std::memmove(Buffer, Buffer + count, Size);
}

void Class_NUC_Communication::Receive(const uint8_t *data, uint32_t length)
{
    if (Navigation == nullptr || data == nullptr || length == 0U) return;
    const uint32_t now = HAL_GetTick();
    if (Size != 0U && now - Last_Byte_Tick > Partial_Timeout_Ms)
    {
        Size = 0U;
        ++Partial_Timeout_Count;
    }
    Last_Byte_Tick = now;
    USB_Byte_Count += length;
    for (uint32_t i = 0; i < length; ++i)
    {
        // 每轮结束时只可能留下不足 30 B 的半帧。USB 包边界与协议帧无关。
        Buffer[Size++] = data[i];
        while (Size != 0U)
        {
            if (Buffer[0] != 0xA5U) { Consume(1U); continue; }
            if (Size < 3U) break;
            const uint16_t command = uint16_t(Buffer[1]) | (uint16_t(Buffer[2]) << 8U);
            if (command != Nav_Command && command != Aim_Command)
            {
                ++Unknown_Command_Count;
                Consume(1U);
                continue;
            }
            const uint8_t expected = command == Nav_Command ? Nav_Length : Aim_Length;
            if (Size < expected) break; // 尚未收齐时忽略数据区和 CRC 中的 A5
            if (!CRCUtility::VerifyCRC16(Buffer, expected))
            {
                ++CRC_Error_Count;
                Consume(1U); // 滑动重同步，保留因丢字节而并入坏帧的下一帧
                continue;
            }
            if (command == Nav_Command)
            {
                using VisionUsbProtocol::ReadFloat;
                Navigation->Publish(ReadFloat(Buffer + 3), ReadFloat(Buffer + 7),
                                    ReadFloat(Buffer + 11), now);
            }
            else
            {
#if USER_TASK_ENABLE_USB_FUSION
                Dispatch_Aim(now);
#else
                // 单导航也按完整长度跳过自瞄包，其载荷不能被误认作导航命令。
                ++Ignored_Aim_Count;
#endif
            }
            Consume(expected);
        }
    }
}

void Class_NUC_Communication::Dispatch_Aim(uint32_t now)
{
    using VisionUsbProtocol::ReadFloat;
    using VisionUsbProtocol::Finite;
    Struct_NUC_Aim_Command cmd{};
    cmd.mode = Buffer[3];
    cmd.yaw = ReadFloat(Buffer + 4);
    cmd.yaw_vel = ReadFloat(Buffer + 8);
    cmd.yaw_acc = ReadFloat(Buffer + 12);
    cmd.pitch = ReadFloat(Buffer + 16);
    cmd.pitch_vel = ReadFloat(Buffer + 20);
    cmd.pitch_acc = ReadFloat(Buffer + 24);
    const bool valid = cmd.mode <= 2U && Finite(cmd.yaw) && Finite(cmd.pitch) &&
        Finite(cmd.yaw_vel) && Finite(cmd.yaw_acc) && Finite(cmd.pitch_vel) &&
        Finite(cmd.pitch_acc) && std::fabs(cmd.yaw) <= 6.283186f &&
        std::fabs(cmd.pitch) <= 1.570797f;

    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Have_Aim = valid;
    if (valid)
    {
        Aim = cmd; // mode=0 为合法的主动释放，立即覆盖旧请求
        Aim_Last_Rx_Tick = now;
        ++Aim_Valid_Count;
    }
    else
    {
        Aim = {};
        ++Aim_Value_Error_Count;
    }
    __set_PRIMASK(irq);
}

bool Class_NUC_Communication::Read_Aim(Struct_NUC_Aim_Command &cmd, uint32_t now,
                                        uint32_t timeout_ms, uint32_t &rx_tick) const
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    rx_tick = Aim_Last_Rx_Tick;
    const bool online = Have_Aim && now - rx_tick <= timeout_ms;
    cmd = online ? Aim : Struct_NUC_Aim_Command{};
    __set_PRIMASK(irq);
    return online;
}

extern "C" void NUC_V2_USB_Rx(const uint8_t *data, uint32_t length)
{
    if (Active != nullptr) Active->Receive(data, length);
}

extern "C" void NUC_V2_USB_Reset(void)
{
    if (Active != nullptr) Active->Reset();
}
