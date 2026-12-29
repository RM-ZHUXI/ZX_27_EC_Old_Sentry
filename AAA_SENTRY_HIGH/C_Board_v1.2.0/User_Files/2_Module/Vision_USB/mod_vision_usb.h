#ifndef MOD_VISION_USB_H
#define MOD_VISION_USB_H
#include "mod_vision_usb_protocol.h"

// 独立于标定/旧USART1协议，USB回调只接收数据，控制周期读取完整命令快照。
class Class_Vision_USB
{
public:
    void Init();
    void Receive(const uint8_t *data, uint32_t length);
    void Reset();
    bool Read_Command(VisionUsbProtocol::Command &cmd, uint32_t now,
                      uint32_t timeout, uint32_t &rx_tick) const;
    void On_Sample(const float q[4], bool valid, uint32_t sequence,
                   uint32_t sample_tick, uint32_t now, uint8_t mode, float bullet_speed);
    void USB_Complete() { ++Tx_Complete_Count; }

    uint32_t Tx_Submit_Count = 0U;
    uint32_t Tx_Complete_Count = 0U;
    uint32_t Tx_Busy_Count = 0U;
    uint32_t Tx_Fail_Count = 0U;
    uint32_t Invalid_Imu_Count = 0U;
    uint32_t USB_Reset_Count = 0U;
    VisionUsbProtocol::StreamParser Parser;

    /* 最近一次成功提交给自瞄的IMU数据，供VOFA/调试读取，避免重复换算。 */
    float Last_Sent_Q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float Last_Sent_Yaw_Rad = 0.0f;
    float Last_Sent_Pitch_Rad = 0.0f;
    uint32_t Last_Sent_Tick = 0U;

    inline const float *Get_Last_Sent_Q() const { return Last_Sent_Q; }
    inline float Get_Last_Sent_Yaw_Rad() const { return Last_Sent_Yaw_Rad; }
    inline float Get_Last_Sent_Pitch_Rad() const { return Last_Sent_Pitch_Rad; }
    inline uint32_t Get_Last_Sent_Tick() const { return Last_Sent_Tick; }

private:
    uint32_t last_sequence = 0U;
    bool have_sample = false;
};
#endif
