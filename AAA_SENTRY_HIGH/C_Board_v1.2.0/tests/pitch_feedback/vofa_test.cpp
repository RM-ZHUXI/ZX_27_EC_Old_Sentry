// [Pitch反馈观测 2026-10-11] Test production TrySendData with fake asynchronous DMA.
#include "mod_Vofa.h"
#include <cassert>
#include <cfloat>
#include <iostream>
#include <string>
#include <algorithm>

static uint8_t* in_flight = nullptr;
static uint16_t in_flight_size = 0;
static unsigned submissions = 0;
static HAL_StatusTypeDef submit_result = HAL_OK;
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef* uart, uint8_t* data, uint16_t size) {
    ++submissions;
    if (submit_result != HAL_OK) return submit_result;
    in_flight = data;
    in_flight_size = size;
    uart->gState = HAL_UART_STATE_BUSY_TX;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*, uint8_t*, uint16_t, uint32_t) {
    assert(false && "Pitch telemetry must not call blocking transmit");
    return HAL_ERROR;
}

int main() {
    mod_Vofa vofa;
    float channels[4] = {-1234.0f, 5678.0f, 2.0f, 1.0f};
    assert(vofa.TrySendData(channels, 4) == HAL_ERROR); // uninitialized
    UART_HandleTypeDef uart;
    vofa.Init(&uart);
    assert(vofa.TrySendData(channels, 4) == HAL_ERROR); // no DMA
    uart.hdmatx = &uart;
    assert(vofa.TrySendData(nullptr, 4) == HAL_ERROR);
    assert(vofa.TrySendData(channels, 0) == HAL_ERROR);
    assert(vofa.TrySendData(channels, mod_Vofa::Max_Channels + 1) == HAL_ERROR);
    assert(submissions == 0);
    assert(vofa.TrySendData(channels, 4) == HAL_OK);
    const std::string expected = "-1234.000000,5678.000000,2.000000,1.000000\n";
    assert(std::string(reinterpret_cast<char*>(in_flight), in_flight_size) == expected);
    channels[0] = 999;
    assert(vofa.TrySendData(channels, 4) == HAL_BUSY);
    assert(std::string(reinterpret_cast<char*>(in_flight), in_flight_size) == expected);
    assert(submissions == 1 && vofa.Tx_Busy_Count == 1 && vofa.Tx_Accepted_Count == 1);
    uart.gState = HAL_UART_STATE_READY; // fake completion
    assert(vofa.TrySendData(channels, 4) == HAL_OK);
    assert(vofa.Tx_Accepted_Count == 2);
    uart.gState = HAL_UART_STATE_READY;
    float oversized[mod_Vofa::Max_Channels];
    for (auto& value : oversized) value = FLT_MAX;
    assert(vofa.TrySendData(oversized, mod_Vofa::Max_Channels) == HAL_ERROR); // never send truncated frame
    assert(submissions == 2);
    submit_result = HAL_ERROR;
    assert(vofa.TrySendData(channels, 4) == HAL_ERROR);
    submit_result = HAL_BUSY;
    assert(vofa.TrySendData(channels, 4) == HAL_BUSY);
    assert(vofa.Tx_Busy_Count == 2 && vofa.Tx_Accepted_Count == 2);
    assert(vofa.Tx_Error_Count == 7);
    // Full STA telemetry must survive a frame >512 bytes; DMA busy cannot overwrite it.
    mod_Vofa vofa16;
    UART_HandleTypeDef uart16;
    uart16.hdmatx = &uart16;
    uart16.gState = HAL_UART_STATE_READY;
    vofa16.Init(&uart16);
    submit_result = HAL_OK;
    float full_channels[mod_Vofa::Max_Channels];
    for (int i = 0; i < mod_Vofa::Max_Channels; ++i) full_channels[i] = (i % 2 == 0) ? 123456789.0f : -123456789.0f;
    assert(vofa16.TrySendData(full_channels, mod_Vofa::Max_Channels) == HAL_OK);
    const std::string full_frame(reinterpret_cast<char*>(in_flight), in_flight_size);
    assert(full_frame.size() > 512U && full_frame.size() < 1024U);
    assert(std::count(full_frame.begin(), full_frame.end(), ',') == mod_Vofa::Max_Channels - 1 && full_frame.back() == '\n');
    full_channels[0] = 0.0f;
    assert(vofa16.TrySendData(full_channels, mod_Vofa::Max_Channels) == HAL_BUSY);
    assert(std::string(reinterpret_cast<char*>(in_flight), in_flight_size) == full_frame);
    std::cout << "VOFA DMA tests passed: framing, lifetime, busy, error, bounds\n";
}
