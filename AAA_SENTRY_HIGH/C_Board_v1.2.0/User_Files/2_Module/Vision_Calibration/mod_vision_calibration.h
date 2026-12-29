#ifndef MOD_VISION_CALIBRATION_H
#define MOD_VISION_CALIBRATION_H

#include <cstdint>

/* [手眼标定USB 2026-10-06] 仅负责43字节姿态上报，不解析/执行控制命令。
 * 采用明确字节偏移，避免float从偏移3开始时的结构体对齐问题。 */
class Class_Vision_Calibration
{
public:
    static constexpr uint16_t Frame_Length = 43U;
    void Init(bool enabled, uint32_t max_age_ms);
    void On_Sample(const float q[4], bool valid, uint32_t sequence,
                   uint32_t sample_tick, uint32_t now_tick);
    static void Build_Frame(uint8_t frame[Frame_Length], const float q[4], uint8_t mode = 0U);
    void USB_Complete(uint32_t now_tick);
    void USB_Reset();
    void USB_Unexpected_Rx(uint32_t length);

    // 以下为CLion可直接监测的量；角度姿态为BMI088融合原始wxyz，不是机械控制角。
    volatile bool Enabled = false;                  // 编译标定模式是否启用。
    volatile uint8_t Source = 1U;                   // 1=板载BMI088，暂不支持动态切换IMU。
    volatile float Quaternion[4] = {};             // 最近一次通过检查并归一化的姿态。
    volatile float Quaternion_Norm = 0.0f;          // 最近输入姿态的归一化前模长。
    volatile bool Imu_Ready = false;                // 最近样本有效且未过期。
    volatile bool Usb_Ready = false;                // USB已枚举且CDC对象存在，不代表主机已解析。
    volatile uint32_t Imu_Age_Ms = 0xFFFFFFFFU;      // 最近一次检查时的样本年龄，ms。
    volatile uint32_t Sample_Sequence = 0U;         // 最近处理的新姿态序号。
    volatile uint32_t Sample_Count = 0U;            // 接受过的有效新姿态数。
    volatile uint32_t Duplicate_Sample_Count = 0U;  // 同一序号不重复上报，防止刷帧伪装更新率。
    volatile uint32_t Imu_Not_Ready_Count = 0U;     // 融合未就绪次数。
    volatile uint32_t Stale_Sample_Count = 0U;      // 拒绝过期样本次数。
    volatile uint32_t Invalid_Quaternion_Count = 0U;// NaN/Inf、零模或模长异常次数。
    volatile uint32_t Tx_Submit_Count = 0U;         // USB接受发送请求数。
    volatile uint32_t Tx_Complete_Count = 0U;       // USB IN完成数，不是主机解析成功数。
    volatile uint32_t Tx_Busy_Count = 0U;           // USB忙导致丢弃当前发送机会的次数。
    volatile uint32_t Tx_Fail_Count = 0U;           // 枚举后底层提交失败数。
    volatile uint32_t Usb_Not_Ready_Count = 0U;     // 未枚举/拔线时跳过次数。
    volatile uint32_t Usb_Reset_Count = 0U;         // CDC初始化/反初始化通知次数。
    volatile uint32_t Last_Tx_Complete_Tick = 0U;    // 最近USB IN完成时刻，ms。
    volatile uint32_t Max_Tx_Interval_Ms = 0U;       // 单次连接内最大完成间隔；亚毫秒抖动由NUC测量。
    volatile uint32_t Unexpected_Rx_Byte_Count = 0U;// 标定模式丢弃的下行字节数。
    uint8_t Tx_Frame[Frame_Length] = {};            // 最近构造帧；实际在途数据另由USB层持有。

private:
    uint32_t Max_Age_Ms = 6U;
    bool Have_Sample = false;
    bool Have_Complete = false;
};

#endif
