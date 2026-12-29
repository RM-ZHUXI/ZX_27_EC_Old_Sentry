// [Pitch反馈观测 2026-10-11] Host-only UART stub; never part of target firmware.
#pragma once
#include <cstdint>
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT };
enum { HAL_UART_STATE_READY = 0x20, HAL_UART_STATE_BUSY_TX = 0x21 };
struct UART_HandleTypeDef {
    void* hdmatx = nullptr;
    uint32_t gState = HAL_UART_STATE_READY;
};
constexpr uint32_t HAL_MAX_DELAY = 0xffffffffU;
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef*, uint8_t*, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*, uint8_t*, uint16_t, uint32_t);
