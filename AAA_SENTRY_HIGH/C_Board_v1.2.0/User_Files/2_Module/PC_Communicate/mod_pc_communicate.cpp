/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_pc_communicate.cpp
  * @brief          : USART1 PC communication implementation.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "mod_pc_communicate.h"
#include <cmath>
#include <cstring>

Class_PC_Communicate PC_Communicate_Object;
static Class_PC_Communicate *PC_Instance = nullptr;

void Class_PC_Communicate::Init(UART_HandleTypeDef *huart)
{
    PC_Instance = this;
    UART_Obj = UART_Init(huart, [](uint8_t *Buffer, uint16_t Length)
    {
        if (PC_Instance != nullptr)
        {
            PC_Instance->UART_RxCpltCallback(Buffer, Length);
        }
    }, 64U);
}

uint16_t Class_PC_Communicate::Calculate_CRC16(const uint8_t *data, uint16_t length) const
{
    if (data == nullptr || length == 0U)
    {
        return 0U;
    }
    return CRCUtility::CalculateCRC16(data, length, 0xFFFFU);
}

void Class_PC_Communicate::Fill_CRC16(uint8_t *data, uint16_t length) const
{
    if (data == nullptr || length < sizeof(uint16_t))
    {
        return;
    }

    const uint16_t payload_len = static_cast<uint16_t>(length - sizeof(uint16_t));
    const uint16_t crc = Calculate_CRC16(data, payload_len);
    data[length - 2U] = static_cast<uint8_t>(crc & 0xFFU);
    data[length - 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
}

bool Class_PC_Communicate::Verify_Vision_Packet(const uint8_t *data) const
{
    if (data == nullptr)
    {
        return false;
    }

    if (data[0] != PC_COMM_SP_HEADER_0 || data[1] != PC_COMM_SP_HEADER_1)
    {
        return false;
    }

    const uint16_t packet_len = sizeof(VisionToGimbal);
    const uint16_t payload_len = static_cast<uint16_t>(packet_len - sizeof(uint16_t));
    const uint16_t received = static_cast<uint16_t>(data[packet_len - 2U]) |
                              (static_cast<uint16_t>(data[packet_len - 1U]) << 8U);
    const uint16_t expected = Calculate_CRC16(data, payload_len);

    /* CRC16 规则与 RoboMaster 常用 CRC16 一致：init=0xFFFF，
     * 校验字段低字节在前。上位机按同样规则计算即可通过。
     */
    return received == expected;
}

bool Class_PC_Communicate::Sanitize_Vision_Packet(VisionToGimbal *packet) const
{
    if (packet == nullptr)
    {
        return false;
    }

    if (packet->mode > 2U)
    {
        return false;
    }

    if (!std::isfinite(packet->yaw) ||
        !std::isfinite(packet->pitch) ||
        !std::isfinite(packet->linear_x) ||
        !std::isfinite(packet->linear_y))
    {
        return false;
    }

    const auto clamp_float = [](float value, float min_value, float max_value) -> float
    {
        if (value < min_value) return min_value;
        if (value > max_value) return max_value;
        return value;
    };

    /* VisionToGimbal.yaw/pitch 是偏差角，单位 deg：
     * YAW = 当前角 + yaw，PITCH = 当前角 - pitch。
     * 这里限制异常值，避免 PC 发 NaN/Inf 或超大偏差直接打飞云台/底盘。
     */
    packet->yaw = clamp_float(packet->yaw, -90.0f, 90.0f);
    packet->pitch = clamp_float(packet->pitch, -45.0f, 45.0f);
    packet->linear_x = clamp_float(packet->linear_x, -5.0f, 5.0f);
    packet->linear_y = clamp_float(packet->linear_y, -5.0f, 5.0f);
    return true;
}

bool Class_PC_Communicate::Try_Send_DMA(uint8_t *data, uint16_t length)
{
    if (UART_Obj == nullptr || UART_Obj->huart == nullptr || data == nullptr || length == 0U)
    {
        return false;
    }

    if (UART_Obj->huart->gState != HAL_UART_STATE_READY)
    {
        ++Tx_Busy_Drop_Count;
        return false;
    }

    return UART_Send_Data(UART_Obj->huart, data, length) == HAL_OK;
}

bool Class_PC_Communicate::Is_Vision_Online(uint32_t timeout_ms) const
{
    if (Last_Vision_Rx_Tick == 0U)
    {
        return false;
    }
    const uint32_t now_tick = HAL_GetTick();
    return (now_tick - Last_Vision_Rx_Tick) <= timeout_ms;
}

void Class_PC_Communicate::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length)
{
constexpr uint16_t Packet_Size = sizeof(VisionToGimbal);

Checksum_Rx_Flag = false;

if (Rx_Data == nullptr || Length < Packet_Size)
{
    return;
}

for (uint16_t i = 0U; (i + Packet_Size) <= Length; ++i)
{
    if (Rx_Data[i] != PC_COMM_SP_HEADER_0 || Rx_Data[i + 1U] != PC_COMM_SP_HEADER_1)
    {
        continue;
    }

    if (!Verify_Vision_Packet(&Rx_Data[i]))
    {
        continue;
    }

    VisionToGimbal packet{};
    std::memcpy(&packet, &Rx_Data[i], Packet_Size);
    if (!Sanitize_Vision_Packet(&packet))
    {
        continue;
    }

    Vision_Packet = packet;
    Checksum_Rx_Flag = true;
    VISION_Rx_Flag = true;
    Last_Vision_Rx_Tick = HAL_GetTick();
    ++Vision_Rx_Count;
    return;
}
}

void Class_PC_Communicate::Output_GimbalToVision(const float q[4],
                                                 float yaw_deg,
                                                 float pitch_deg,
                                                 float bullet_speed,
                                                 uint16_t bullet_count)
{
    if (UART_Obj == nullptr || UART_Obj->huart == nullptr)
    {
        return;
    }

    Gimbal_Packet.head[0] = PC_COMM_SP_HEADER_0;
    Gimbal_Packet.head[1] = PC_COMM_SP_HEADER_1;
    if (q != nullptr)
    {
        Gimbal_Packet.q[0] = q[0];
        Gimbal_Packet.q[1] = q[1];
        Gimbal_Packet.q[2] = q[2];
        Gimbal_Packet.q[3] = q[3];
    }
    else
    {
        Gimbal_Packet.q[0] = 1.0f;
        Gimbal_Packet.q[1] = 0.0f;
        Gimbal_Packet.q[2] = 0.0f;
        Gimbal_Packet.q[3] = 0.0f;
    }
    Gimbal_Packet.yaw = yaw_deg;
    Gimbal_Packet.pitch = pitch_deg;
    Gimbal_Packet.bullet_speed = bullet_speed;
    Gimbal_Packet.bullet_count = bullet_count;
    Gimbal_Packet.crc16 = 0U;

    std::memcpy(Gimbal_Tx_Buffer, &Gimbal_Packet, sizeof(GimbalToVision));
    Fill_CRC16(Gimbal_Tx_Buffer, sizeof(GimbalToVision));
    Try_Send_DMA(Gimbal_Tx_Buffer, sizeof(GimbalToVision));
}

void Class_PC_Communicate::Output_RefreeData(uint8_t stage_enum,
                                             uint16_t stage_remain_time,
                                             uint16_t current_hp,
                                             uint8_t middle_buff_status)
{
    if (UART_Obj == nullptr || UART_Obj->huart == nullptr)
    {
        return;
    }

    Refree_Packet.header = PC_COMM_REFREE_HEADER;
    Refree_Packet.stage_enum = stage_enum;
    Refree_Packet.stage_remain_time = stage_remain_time;
    Refree_Packet.current_hp = current_hp;
    Refree_Packet.middle_buff_status = middle_buff_status;
    Refree_Packet.end_of_frame = PC_COMM_REFREE_END;

    std::memcpy(Refree_Tx_Buffer, &Refree_Packet, sizeof(RefreeData));
    Try_Send_DMA(Refree_Tx_Buffer, sizeof(RefreeData));
}


extern "C" void USB_Interaction(uint8_t* Buf, uint32_t Len)
{
    /* USB CDC 虚拟串口保留枚举/空接收；上位机控制统一走 USART1 + PC_Communicate。 */
    (void)Buf;
    (void)Len;
}
