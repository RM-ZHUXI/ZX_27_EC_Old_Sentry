#include "mod_vision_usb.h"
#include "task_config.h"
#include "usbd_cdc_if.h"
#include "main.h"

namespace { Class_Vision_USB *Active_Vision_USB = nullptr; }

void Class_Vision_USB::Init()
{
    Active_Vision_USB = this;
    Reset();
}

void Class_Vision_USB::Reset()
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Parser.Reset();
    have_sample = false;
    Last_Sent_Q[0] = 1.0f;
    Last_Sent_Q[1] = 0.0f;
    Last_Sent_Q[2] = 0.0f;
    Last_Sent_Q[3] = 0.0f;
    Last_Sent_Yaw_Rad = 0.0f;
    Last_Sent_Pitch_Rad = 0.0f;
    Last_Sent_Tick = 0U;
    ++USB_Reset_Count;
    __set_PRIMASK(irq);
}

void Class_Vision_USB::Receive(const uint8_t *data, uint32_t length)
{
    // 有界流解析；与控制中断快照互斥，防止发布一半的帧被高优先级读走。
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    Parser.Feed(data, length, HAL_GetTick());
    __set_PRIMASK(irq);
}

bool Class_Vision_USB::Read_Command(VisionUsbProtocol::Command &cmd, uint32_t now,
                                    uint32_t timeout, uint32_t &rx_tick) const
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const bool have = Parser.have_packet;
    cmd = Parser.latest;
    rx_tick = Parser.tick;
    __set_PRIMASK(irq);
    return have && now - rx_tick <= timeout;
}

void Class_Vision_USB::On_Sample(const float q[4], bool valid, uint32_t sequence,
                                 uint32_t sample_tick, uint32_t now,
                                 uint8_t mode, float bullet_speed)
{
    using namespace VisionUsbProtocol;
    float normalized[4], yaw, pitch;
    if (!valid || now - sample_tick > USER_TASK_USB_AUTOAIM_MAX_IMU_AGE_MS ||
        !Quaternion(q, normalized, yaw, pitch))
    {
        ++Invalid_Imu_Count;
        return;
    }
    if (have_sample && sequence == last_sequence) return;
    have_sample = true;
    last_sequence = sequence;
    if (!Finite(bullet_speed) || bullet_speed < 0.0f) bullet_speed = 0.0f;
    // q直接沿用标定的原始MEKF本体系->惯性系，不叠控制零位/电机编码器变换。
    // 标量角按算法瞄准约定输出；pitch抬头为负，因此不等于q的正向Euler pitch。
    const float vision_yaw = WrapDeg(yaw * RadToDeg - USER_TASK_USB_AUTOAIM_YAW_OFFSET_DEG) /
                             USER_TASK_USB_AUTOAIM_YAW_SIGN * DegToRad;
    const float vision_pitch = (pitch * RadToDeg - USER_TASK_USB_AUTOAIM_PITCH_OFFSET_DEG) /
                                USER_TASK_USB_AUTOAIM_PITCH_SIGN * DegToRad;
    uint8_t frame[FeedbackLength];
    BuildFeedback(frame, mode, normalized, vision_yaw, vision_pitch, bullet_speed);
    // CDC空闲后复制到持久发送缓冲；BUSY时跳过样本，不改写在途包。
    const uint8_t result = CDC_Transmit_FS(frame, FeedbackLength);
    if (result == USBD_OK)
    {
        for (uint8_t i = 0U; i < 4U; ++i) Last_Sent_Q[i] = normalized[i];
        Last_Sent_Yaw_Rad = vision_yaw;
        Last_Sent_Pitch_Rad = vision_pitch;
        Last_Sent_Tick = now;
        ++Tx_Submit_Count;
    }
    else if (result == USBD_BUSY) ++Tx_Busy_Count;
    else ++Tx_Fail_Count;
}

extern "C" void Vision_AutoAim_USB_Rx(const uint8_t *data, uint32_t length)
{
    if (Active_Vision_USB != nullptr) Active_Vision_USB->Receive(data, length);
}
extern "C" void Vision_AutoAim_USB_Reset(void)
{
    if (Active_Vision_USB != nullptr) Active_Vision_USB->Reset();
}
extern "C" void Vision_AutoAim_USB_Complete(uint32_t length)
{
    if (Active_Vision_USB != nullptr && length == VisionUsbProtocol::FeedbackLength)
        Active_Vision_USB->USB_Complete();
}
