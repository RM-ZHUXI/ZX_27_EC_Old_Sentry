#include "mod_vision_calibration.h"
#include "alg_crc.h"
#include "usbd_cdc_if.h"
#include "main.h"
#include <cmath>
#include <cstring>
#include <limits>

extern "C" uint8_t Vision_Calibration_USB_IsReady(void);

namespace
{
Class_Vision_Calibration *Active_Calibration = nullptr;
static_assert(sizeof(float) == 4U && std::numeric_limits<float>::is_iec559,
              "Calibration wire format requires IEEE754 float32");

// [手眼标定USB 2026-10-06] 位检查在工程Release的-Ofast下也不会丢失NaN/Inf检查。
bool Finite_Float(float value)
{
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

void Put_Float_LE(uint8_t *out, float value)
{
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (uint8_t i = 0U; i < 4U; ++i) out[i] = static_cast<uint8_t>(bits >> (8U * i));
}
}

void Class_Vision_Calibration::Init(bool enabled, uint32_t max_age_ms)
{
    Enabled = enabled;
    Max_Age_Ms = max_age_ms;
    Active_Calibration = this;
}

void Class_Vision_Calibration::Build_Frame(uint8_t frame[Frame_Length], const float q[4], uint8_t mode)
{
    // [手眼标定USB 2026-10-06] 上报SP/mode/wxyz，其余非标定字段全0；CRC覆盖前41字节。
    std::memset(frame, 0, Frame_Length);
    frame[0] = 0x53U;
    frame[1] = 0x50U;
    frame[2] = mode;
    for (uint8_t i = 0U; i < 4U; ++i) Put_Float_LE(frame + 3U + 4U * i, q[i]);
    CRCUtility::AppendCRC16(frame, Frame_Length);
}

void Class_Vision_Calibration::On_Sample(const float q[4], bool valid, uint32_t sequence,
                                       uint32_t sample_tick, uint32_t now_tick)
{
    if (!Enabled) return;
    Usb_Ready = Vision_Calibration_USB_IsReady() != 0U;
    Imu_Ready = false;
    Imu_Age_Ms = valid ? now_tick - sample_tick : 0xFFFFFFFFU;
    if (!valid)
    {
        ++Imu_Not_Ready_Count;
        return;
    }
    if (Imu_Age_Ms > Max_Age_Ms)
    {
        ++Stale_Sample_Count;
        return;
    }
    if (q == nullptr || !Finite_Float(q[0]) || !Finite_Float(q[1]) ||
        !Finite_Float(q[2]) || !Finite_Float(q[3]))
    {
        Quaternion_Norm = 0.0f;
        ++Invalid_Quaternion_Count;
        return;
    }
    const float norm2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    // 只修正接近单位长度的舍入误差；严重异常不能靠归一化掩盖。
    if (!Finite_Float(norm2) || norm2 < 0.81f || norm2 > 1.21f)
    {
        Quaternion_Norm = 0.0f;
        ++Invalid_Quaternion_Count;
        return;
    }
    Quaternion_Norm = std::sqrt(norm2);
    Imu_Ready = true;
    if (Have_Sample && sequence == Sample_Sequence)
    {
        ++Duplicate_Sample_Count;
        return;
    }
    Have_Sample = true;
    Sample_Sequence = sequence;
    ++Sample_Count;
    float normalized[4];
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        normalized[i] = q[i] / Quaternion_Norm;
        Quaternion[i] = normalized[i];
    }
    if (!Usb_Ready)
    {
        ++Usb_Not_Ready_Count;
        return;
    }
    Build_Frame(Tx_Frame, normalized);
    // USB层在空闲后复制到自有持久缓冲；忙时跳过，不排队补发历史姿态。
    const uint8_t result = CDC_Transmit_FS(Tx_Frame, Frame_Length);
    if (result == USBD_OK) ++Tx_Submit_Count;
    else if (result == USBD_BUSY) ++Tx_Busy_Count;
    else ++Tx_Fail_Count;
}

void Class_Vision_Calibration::USB_Complete(uint32_t now_tick)
{
    ++Tx_Complete_Count;
    if (Have_Complete)
    {
        const uint32_t interval = now_tick - Last_Tx_Complete_Tick;
        if (interval > Max_Tx_Interval_Ms) Max_Tx_Interval_Ms = interval;
    }
    Last_Tx_Complete_Tick = now_tick;
    Have_Complete = true;
}

void Class_Vision_Calibration::USB_Reset()
{
    // [手眼标定USB 2026-10-06] 重连不重放历史帧；跨连接间隔不记入最大周期抖动。
    Usb_Ready = false;
    Have_Complete = false;
    ++Usb_Reset_Count;
}

void Class_Vision_Calibration::USB_Unexpected_Rx(uint32_t length)
{
    Unexpected_Rx_Byte_Count += length;
}

// C语言CDC回调只更新诊断，不发包、不操作电机；初始化前收到通知可安全忽略。
extern "C" void Vision_Calibration_USB_Complete(uint32_t length)
{
    if (Active_Calibration != nullptr && Active_Calibration->Enabled &&
        length == Class_Vision_Calibration::Frame_Length)
        Active_Calibration->USB_Complete(HAL_GetTick());
}
extern "C" void Vision_Calibration_USB_Reset(void)
{
    if (Active_Calibration != nullptr) Active_Calibration->USB_Reset();
}
extern "C" void Vision_Calibration_USB_Unexpected_Rx(uint32_t length)
{
    if (Active_Calibration != nullptr) Active_Calibration->USB_Unexpected_Rx(length);
}
