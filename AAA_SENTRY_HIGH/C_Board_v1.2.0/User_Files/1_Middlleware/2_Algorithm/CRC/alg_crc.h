/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : alg_crc.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef CRC_UTILITY_H
#define CRC_UTILITY_H

#include <cstdint>
#include <cstddef>

namespace CRCUtility {
    // 声明外部可见的表
    extern const uint8_t CRC8_TABLE[256];
    extern const uint16_t CRC16_TABLE[256];

    extern const uint8_t CRC8_INIT;
    extern const uint16_t CRC16_INIT;

    uint8_t CalculateCRC8(const uint8_t* data, std::size_t length, uint8_t init_value = 0xFF);
    bool VerifyCRC8(const uint8_t* data_with_crc, std::size_t total_length);
    void AppendCRC8(uint8_t* message_to_append, std::size_t total_length);

    uint16_t CalculateCRC16(const uint8_t* data, std::size_t length, uint16_t init_value = 0xFFFF);
    bool VerifyCRC16(const uint8_t* data_with_crc, std::size_t total_length);
    void AppendCRC16(uint8_t* message_to_append, std::size_t total_length);
}

#endif