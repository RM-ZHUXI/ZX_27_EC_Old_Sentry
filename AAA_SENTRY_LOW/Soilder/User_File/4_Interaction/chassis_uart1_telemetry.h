#pragma once
#include <cmath>
#include <cstdint>
#include <limits>

namespace Chassis_UART1_Telemetry
{
constexpr uint32_t Period_Ms = 20U;
constexpr unsigned Channel_Count = 18U;
// 10 tick digits, 17 comma-prefixed signed values up to -9999.000, LF and NUL.
constexpr unsigned Line_Capacity = 10U + (Channel_Count - 1U) * 10U + 2U;
// USART1 at 115200 baud, 8N1. The terminating NUL is not transmitted.
static_assert((Line_Capacity - 1U) * 10U * 1000U <= 115200U * Period_Ms,
              "FireWater frame exceeds the USART1 byte budget");
inline float Invalid() { return std::numeric_limits<float>::quiet_NaN(); }

struct Frame {
    uint32_t timestamp_ms = 0U; // Integer tick avoids float losing millisecond resolution.
    float values[Channel_Count - 1U] = {};
};

// Integer formatting only; no float printf in the 1ms control path.
inline uint16_t Encode(char *destination, unsigned capacity, const Frame &f) {
    if (destination == nullptr || capacity == 0U) return 0U;
    char line[Line_Capacity];
    unsigned used = 0U;
    auto integer = [&](uint32_t value) {
        char reversed[10]; unsigned n = 0U;
        do { reversed[n++] = static_cast<char>('0' + value % 10U); value /= 10U; } while (value);
        while (n) line[used++] = reversed[--n];
    };
    integer(f.timestamp_ms);
    for (unsigned i=0; i<Channel_Count-1U; ++i) {
        line[used++] = ',';
        const float value = f.values[i];
        if (!std::isfinite(value)) {
            line[used++] = 'n'; line[used++] = 'a'; line[used++] = 'n';
            continue;
        }
        if (std::fabs(value) > 9999.0f) return 0U;
        if (value < 0.0f) line[used++] = '-';
        const uint32_t milli = static_cast<uint32_t>(std::fabs(value) * 1000.0f + 0.5f);
        integer(milli / 1000U);
        line[used++] = '.';
        line[used++] = static_cast<char>('0' + milli / 100U % 10U);
        line[used++] = static_cast<char>('0' + milli / 10U % 10U);
        line[used++] = static_cast<char>('0' + milli % 10U);
    }
    line[used++] = '\n';
    if (used + 1U > capacity) return 0U;
    for (unsigned i=0; i<used; ++i) destination[i] = line[i];
    destination[used] = '\0';
    return static_cast<uint16_t>(used);
}
}
