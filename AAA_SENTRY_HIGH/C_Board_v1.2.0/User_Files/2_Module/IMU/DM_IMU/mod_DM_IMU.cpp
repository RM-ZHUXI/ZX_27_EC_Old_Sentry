/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_DM_IMU.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/5
  * @version        : v1.1
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "../DM_IMU/mod_DM_IMU.h"
#include "stm32f4xx_hal.h"
#include <cmath>
#include <cstring>

/*
 * 说明：
 * 当前 DM-IMU 请求协议按新固件与 V1.2 说明书固定为：
 *   StdId = Imu_Id
 *   DLC   = 8
 *   DATA  = {0xCC, REG_ID, 0x00, 0xDD, 0x00, 0x00, 0x00, 0x00}
 * 不再使用旧手册中的 0x6FF + [CANID_L, CANID_H, RID, 0xCC] 请求格式。
 */

void Class_DM_IMU::Init(CAN_HandleTypeDef *hcan, uint16_t imu_id)
{
    CAN_Handler = hcan;
    Imu_Id = imu_id;
    Data = {};
    Data.Quaternion[0] = 1.0f;
    Diag = {};
    std::memset(Accel_Raw, 0, sizeof(Accel_Raw));
    Accel_Rx_Count = Accel_Last_Rx_Tick = 0U;
    Last_Yaw = 0.0f;
    Circle = 0;
    /* [双YAW反馈链 2026-08-01]
     * 新增：初始化连续Yaw差分状态，首帧只同步、不输出伪角速度。 */
    Last_Yaw_Total_For_Rate = 0.0;
    Last_Euler_Tick = 0U;
    Yaw_Rate_Ready = false;
}

bool Class_DM_IMU::Is_Alive(uint32_t timeout_ms, uint32_t now_tick) const
{
    if (Diag.Rx_Count == 0U || Diag.Last_Rx_Tick == 0U)
    {
        return false;
    }

    if (now_tick == 0U)
    {
        now_tick = HAL_GetTick();
    }

    return (now_tick - Diag.Last_Rx_Tick) <= timeout_ms;
}

int Class_DM_IMU::Float_To_Uint(float x_float, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return static_cast<int>((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}

float Class_DM_IMU::Uint_To_Float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void Class_DM_IMU::Request_Euler()
{
    if (CAN_Handler == nullptr)
    {
        return;
    }

    /* [DM-IMU新固件DLC兼容 2026-09-29]
     * 修改：欧拉角读请求从旧固件曾兼容的DLC=4改为说明书规定的DLC=8；
     * DATA[4:7]是读操作的32位数据域，必须显式清零，避免新固件因帧长或保留字节不完整而丢弃请求。 */
    uint8_t tx_data[8] = {
        0xCC,
        DM_IMU_EUL_REG,
        0x00,
        0xDD,
        0x00,
        0x00,
        0x00,
        0x00
    };

    CAN_Send_Data(CAN_Handler, Imu_Id, tx_data, 8);

    ++Diag.Request_Count;
    Diag.Last_Request_Tick = HAL_GetTick();
}

void Class_DM_IMU::Request_Accel()
{
    if (CAN_Handler == nullptr) return;
    uint8_t request[8] = {0xCC, DM_IMU_ACC_REG, 0x00, 0xDD, 0, 0, 0, 0};
    CAN_Send_Data(CAN_Handler, Imu_Id, request, sizeof(request));
}

bool Class_DM_IMU::Copy_Accel_Frame(uint8_t out[8], uint32_t &sequence) const
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const bool valid = Accel_Rx_Count != 0U &&
        static_cast<uint32_t>(HAL_GetTick() - Accel_Last_Rx_Tick) <= 20U;
    sequence = Accel_Rx_Count;
    if (valid) std::memcpy(out, Accel_Raw, sizeof(Accel_Raw));
    __set_PRIMASK(mask);
    return valid;
}

void Class_DM_IMU::CAN_RxCpltCallback(uint32_t std_id, uint8_t *data, uint16_t len)
{
    if (len != 8 || data == nullptr)
    {
        return;
    }

    if (std_id == DM_IMU_MSTID || std_id == DM_IMU_MSTID2)
    {
        const uint32_t now_tick = HAL_GetTick();
        if (data[0] == DM_IMU_ACC_REG) {
            std::memcpy(Accel_Raw, data, sizeof(Accel_Raw));
            Accel_Last_Rx_Tick = now_tick;
            ++Accel_Rx_Count;
            return;
        }
        // ACK/gyro/quaternion packets must not be interpreted as Euler feedback.
        if (data[0] != DM_IMU_EUL_REG) return;
        ++Diag.Rx_Count;
        Diag.Last_Rx_Tick = now_tick;
        Diag.Last_StdId = std_id;
        std::memcpy(Diag.Last_Raw, data, 8);
        Update_Euler(data, now_tick);
    }
}

void Class_DM_IMU::Update_Euler(uint8_t *data, uint32_t now_tick)
{
    int euler[3];
    euler[0] = data[3] << 8 | data[2];
    euler[1] = data[5] << 8 | data[4];
    euler[2] = data[7] << 8 | data[6];

    Data.Pitch = Uint_To_Float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
    Data.Yaw   = Uint_To_Float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);
    Data.Roll  = Uint_To_Float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);

    const float half_roll = Data.Roll * 0.5f / 57.2957795f;
    const float half_pitch = Data.Pitch * 0.5f / 57.2957795f;
    const float half_yaw = Data.Yaw * 0.5f / 57.2957795f;
    const float cr = cosf(half_roll);
    const float sr = sinf(half_roll);
    const float cp = cosf(half_pitch);
    const float sp = sinf(half_pitch);
    const float cy = cosf(half_yaw);
    const float sy = sinf(half_yaw);

    Data.Quaternion[0] = cr * cp * cy + sr * sp * sy;
    Data.Quaternion[1] = sr * cp * cy - cr * sp * sy;
    Data.Quaternion[2] = cr * sp * cy + sr * cp * sy;
    Data.Quaternion[3] = cr * cp * sy - sr * sp * cy;

    const float bias = Data.Yaw - Last_Yaw;
    Last_Yaw = Data.Yaw;
    if (bias > 180.0f) Circle--;
    if (bias < -180.0f) Circle++;
    Data.Yaw_Total = static_cast<double>(Data.Yaw) + 360.0 * Circle;

    /* [大YAW启动世界零点 2026-08-02]
     * 新增：第一帧有效欧拉角只在RAM中锁存为本次启动世界0deg；之后始终使用连续角差值，
     * 不会因暂停上位机、CAN短时离线或跨越正负180deg而重新归零。epoch写入0x312，
     * 让下板在上板重启或坐标重建后先失能并重新无扰握手。 */
    if (!Data.Yaw_Startup_Zero_Valid)
    {
        Data.Yaw_Startup_Zero_Raw_Deg = Data.Yaw_Total;
        Data.Yaw_Startup_Zero_Valid = true;
        ++Data.Yaw_Startup_Zero_Capture_Count;

        const int64_t zero_mdeg = static_cast<int64_t>(
            std::llround(Data.Yaw_Startup_Zero_Raw_Deg * 1000.0));
        const uint64_t zero_bits = static_cast<uint64_t>(zero_mdeg);
        uint8_t epoch = static_cast<uint8_t>(
            (zero_bits ^ (zero_bits >> 8U) ^ (zero_bits >> 16U) ^ (zero_bits >> 24U)) & 0x0FU);
        Data.Yaw_Coordinate_Epoch = (epoch == 0U) ? 1U : epoch;
    }
    Data.Yaw_From_Startup_Zero_Deg =
        Data.Yaw_Total - Data.Yaw_Startup_Zero_Raw_Deg;

    /* [双YAW反馈链 2026-08-01]
     * 新增：对连续Yaw做带时间戳差分和一阶低通，跨±180°时不会产生整圈速度尖峰。
     * 接收间隔异常大于50ms时重新同步，禁止把离线间隔误算成瞬时角速度。 */
    if (Last_Euler_Tick != 0U)
    {
        const uint32_t dt_ms = now_tick - Last_Euler_Tick;
        if (dt_ms > 0U && dt_ms <= 50U)
        {
            const float raw_rate_dps = static_cast<float>((Data.Yaw_Total - Last_Yaw_Total_For_Rate) *
                                                          (1000.0 / static_cast<double>(dt_ms)));
            constexpr float rate_lpf_alpha = 0.20f;
            Data.Yaw_Rate_Dps += rate_lpf_alpha * (raw_rate_dps - Data.Yaw_Rate_Dps);
            Yaw_Rate_Ready = true;
        }
        else
        {
            Data.Yaw_Rate_Dps = 0.0f;
            Yaw_Rate_Ready = false;
        }
    }
    else
    {
        Data.Yaw_Rate_Dps = 0.0f;
        Yaw_Rate_Ready = false;
    }

    Last_Yaw_Total_For_Rate = Data.Yaw_Total;
    Last_Euler_Tick = now_tick;
}
