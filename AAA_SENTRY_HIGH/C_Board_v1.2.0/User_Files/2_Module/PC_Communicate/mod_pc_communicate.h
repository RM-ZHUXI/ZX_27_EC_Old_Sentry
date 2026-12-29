/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_pc_communicate.h
  * @brief          : USART1 PC communication for Vision/Gimbal/Referee packets.
  * @attention      : 统一上位机通信入口：USART1 接收 VisionToGimbal，
  *                   USART1 上发 GimbalToVision 与 RefreeData。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef DVC_PC_COMMUNICATE_H
#define DVC_PC_COMMUNICATE_H

#include "drv_usart.h"
#include "alg_crc.h"
#include <cstdint>

static constexpr uint8_t PC_COMM_SP_HEADER_0 = static_cast<uint8_t>('S');
static constexpr uint8_t PC_COMM_SP_HEADER_1 = static_cast<uint8_t>('P');
static constexpr uint8_t PC_COMM_REFREE_HEADER = static_cast<uint8_t>('@');
static constexpr uint8_t PC_COMM_REFREE_END    = static_cast<uint8_t>('#');

struct __attribute__((packed)) GimbalToVision
{
    uint8_t head[2] = {PC_COMM_SP_HEADER_0, PC_COMM_SP_HEADER_1};
    float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};     // wxyz 顺序，来源于 IMU 姿态解算
    float yaw = 0.0f;                          // IMU 解算欧拉角 yaw，单位 deg
    float pitch = 0.0f;                        // IMU 解算欧拉角 pitch，单位 deg
    float bullet_speed = 0.0f;                 // 裁判系统实时弹速；没有则填发射配置值
    uint16_t bullet_count = 0U;                // 子弹累计发送次数，本工程按触发上升沿累计
    uint16_t crc16 = 0U;
};

static_assert(sizeof(GimbalToVision) <= 64U, "GimbalToVision must be <= 64 bytes");
static_assert(sizeof(GimbalToVision) == 34U, "GimbalToVision packed size changed");

struct __attribute__((packed)) VisionToGimbal
{
    uint8_t head[2] = {PC_COMM_SP_HEADER_0, PC_COMM_SP_HEADER_1};
    uint8_t mode = 0U;                         // 0: 空闲, 1: 后置, 2: 前置
    float yaw = 0.0f;                          // 自瞄给云台使用的 YAW 控制值
    float pitch = 0.0f;                        // 自瞄给云台使用的 PITCH 控制值
    float linear_x = 0.0f;                     // 导航 X 速度，收到后通过 CAN2 发给下板
    float linear_y = 0.0f;                     // 导航 Y 速度，收到后通过 CAN2 发给下板
    uint8_t all = 0U;                          // 保留位，当前只透传给下板
    uint16_t crc16 = 0U;
};

static_assert(sizeof(VisionToGimbal) <= 64U, "VisionToGimbal must be <= 64 bytes");
static_assert(sizeof(VisionToGimbal) == 22U, "VisionToGimbal packed size changed");

struct __attribute__((packed)) RefreeData
{
    uint8_t header = PC_COMM_REFREE_HEADER;
    uint8_t stage_enum = 0U;
    uint16_t stage_remain_time = 0U;
    uint16_t current_hp = 0U;
    uint8_t middle_buff_status = 0U;
    uint8_t end_of_frame = PC_COMM_REFREE_END;
};

static_assert(sizeof(RefreeData) == 8U, "RefreeData packed size must be 8 bytes");

class Class_PC_Communicate
{
public:
    void Init(UART_HandleTypeDef *huart);
    void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);

    void Output_GimbalToVision(const float q[4],
                               float yaw_deg,
                               float pitch_deg,
                               float bullet_speed,
                               uint16_t bullet_count);

    void Output_RefreeData(uint8_t stage_enum,
                           uint16_t stage_remain_time,
                           uint16_t current_hp,
                           uint8_t middle_buff_status);

    bool Is_Ready() const { return UART_Obj != nullptr; }
    bool Is_Vision_Online(uint32_t timeout_ms = 100U) const;

    const VisionToGimbal &Get_VisionToGimbal() const { return Vision_Packet; }
    uint8_t Get_Vision_Mode() const { return Vision_Packet.mode; }
    float Get_Vision_Yaw() const { return Vision_Packet.yaw; }
    float Get_Vision_Pitch() const { return Vision_Packet.pitch; }
    float Get_Linear_X() const { return Vision_Packet.linear_x; }
    float Get_Linear_Y() const { return Vision_Packet.linear_y; }
    uint8_t Get_All() const { return Vision_Packet.all; }

    bool VISION_Rx_Flag = false;               // 有新 VisionToGimbal 包等待上层消费
    bool Checksum_Rx_Flag = false;

private:
    Struct_UART_Manage_Object *UART_Obj = nullptr;
    VisionToGimbal Vision_Packet = {};
    GimbalToVision Gimbal_Packet = {};
    RefreeData Refree_Packet = {};
    // GimbalToVision 与 RefreeData 必须使用不同 TX 缓冲区，避免 DMA 发送过程中被另一种包覆盖。
    uint8_t Gimbal_Tx_Buffer[64] = {};
    uint8_t Refree_Tx_Buffer[sizeof(RefreeData)] = {};
    uint32_t Last_Vision_Rx_Tick = 0U;
    uint32_t Vision_Rx_Count = 0U;
    uint32_t Tx_Busy_Drop_Count = 0U;

    uint16_t Calculate_CRC16(const uint8_t *data, uint16_t length) const;
    bool Verify_Vision_Packet(const uint8_t *data) const;
    bool Sanitize_Vision_Packet(VisionToGimbal *packet) const;
    void Fill_CRC16(uint8_t *data, uint16_t length) const;
    bool Try_Send_DMA(uint8_t *data, uint16_t length);
};

extern Class_PC_Communicate PC_Communicate_Object;

#endif
