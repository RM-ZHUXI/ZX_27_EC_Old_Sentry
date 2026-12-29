#ifndef MOD_VISION_USB_PROTOCOL_H
#define MOD_VISION_USB_PROTOCOL_H

#include "alg_crc.h"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

// 与算法 armor_follow_test 对接；显式字节偏移避免结构体填充及未对齐访问。
namespace VisionUsbProtocol
{
constexpr uint16_t CommandLength = 29U;
constexpr uint16_t FeedbackLength = 43U;
constexpr float RadToDeg = 57.29577951308232f;
constexpr float DegToRad = 0.017453292519943295f;
static_assert(sizeof(float) == 4U && std::numeric_limits<float>::is_iec559,
              "Vision protocol requires IEEE754 float32");

inline bool Finite(float value)
{
    // 工程Release使用-Ofast，不能依赖可能被优化掉的isfinite。
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

inline float ReadFloat(const uint8_t *p)
{
    const uint32_t bits = uint32_t(p[0]) | (uint32_t(p[1]) << 8U) |
                          (uint32_t(p[2]) << 16U) | (uint32_t(p[3]) << 24U);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

inline void WriteFloat(uint8_t *p, float value)
{
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (uint8_t i = 0; i < 4U; ++i) p[i] = uint8_t(bits >> (8U * i));
}

struct Command
{
    uint8_t fire_mode = 0U; //  下行：默认跟随，0算法不接管开火；1算法接管开火
    float yaw = 0.0f;
    float yaw_vel = 0.0f;
    float yaw_acc = 0.0f;
    float pitch = 0.0f;
    float pitch_vel = 0.0f;
    float pitch_acc = 0.0f;
};

inline bool RequestsFire(uint8_t fire_mode) { return fire_mode != 0U; }

inline bool Decode(const uint8_t *data, Command &out)
{
    if (data[0] != 'S' || data[1] != 'P' || data[2] > 1U ||
        !CRCUtility::VerifyCRC16(data, CommandLength)) return false;
    Command cmd;
    cmd.fire_mode = data[2];
    cmd.yaw = ReadFloat(data + 3U);
    cmd.yaw_vel = ReadFloat(data + 7U);
    cmd.yaw_acc = ReadFloat(data + 11U);
    cmd.pitch = ReadFloat(data + 15U);
    cmd.pitch_vel = ReadFloat(data + 19U);
    cmd.pitch_acc = ReadFloat(data + 23U);
    if (!Finite(cmd.yaw) || !Finite(cmd.yaw_vel) || !Finite(cmd.yaw_acc) ||
        !Finite(cmd.pitch) || !Finite(cmd.pitch_vel) || !Finite(cmd.pitch_acc)) return false;
    // 删去跟随判断，云台始终跟随
    if ( std::fabs(cmd.yaw) > 6.283186f ||
                           std::fabs(cmd.pitch) > 1.570797f ) return false;
    out = cmd;
    return true;
}

inline bool Quaternion(const float q[4], float normalized[4], float &yaw, float &pitch)
{
    if (q == nullptr) return false;
    for (uint8_t i = 0; i < 4U; ++i) if (!Finite(q[i])) return false;
    const float norm2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (!Finite(norm2) || norm2 < 0.81f || norm2 > 1.21f) return false;
    const float norm = std::sqrt(norm2);
    for (uint8_t i = 0; i < 4U; ++i) normalized[i] = q[i] / norm;
    const float w = normalized[0], x = normalized[1], y = normalized[2], z = normalized[3];
    yaw = std::atan2(2.0f * (w*z + x*y), 1.0f - 2.0f * (y*y + z*z));
    float sin_pitch = 2.0f * (w*y - z*x);
    if (sin_pitch > 1.0f) sin_pitch = 1.0f;
    if (sin_pitch < -1.0f) sin_pitch = -1.0f;
    pitch = std::asin(sin_pitch);
    return true;
}

inline float WrapDeg(float deg)
{
    deg = std::fmod(deg + 180.0f, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg - 180.0f;
}

inline void BuildFeedback(uint8_t frame[FeedbackLength], uint8_t mode,
                          const float q[4], float yaw_rad, float pitch_rad,
                          float bullet_speed)
{
    std::memset(frame, 0, FeedbackLength);
    frame[0] = 'S'; frame[1] = 'P'; frame[2] = mode;
    for (uint8_t i = 0; i < 4U; ++i) WriteFloat(frame + 3U + 4U*i, q[i]);
    WriteFloat(frame + 19U, yaw_rad);
    // yaw_vel@23、pitch_vel@31、bullet_count@39按对方允许暂填0；没有伪造测速。
    WriteFloat(frame + 27U, pitch_rad);
    WriteFloat(frame + 35U, bullet_speed);
    CRCUtility::AppendCRC16(frame, FeedbackLength); // 前41字节，低字节在前。
}

class StreamParser
{
public:
    Command latest{};
    uint32_t tick = 0U;
    uint32_t accepted = 0U;
    uint32_t rejected = 0U;
    bool have_packet = false;

    void Reset() { size = 0U; have_packet = false; latest = {}; }

    void Feed(const uint8_t *data, uint32_t length, uint32_t now)
    {
        if (data == nullptr) return;
        if (size != 0U && now - last_byte_tick > 100U) size = 0U;
        last_byte_tick = now;
        for (uint32_t i = 0; i < length; ++i)
        {
            buffer[size++] = data[i];
            // 字节流窗口：支持任意分包、连续多帧、前导噪声、坏帧后重同步。
            while (size > 0U && (buffer[0] != 'S' || (size > 1U && buffer[1] != 'P')))
                Shift();
            if (size == CommandLength)
            {
                Command cmd;
                if (Decode(buffer, cmd))
                {
                    latest = cmd; tick = now; have_packet = true; ++accepted; size = 0U;
                }
                else { ++rejected; Shift(); }
            }
        }
    }

private:
    uint8_t buffer[CommandLength] = {};
    uint16_t size = 0U;
    uint32_t last_byte_tick = 0U;
    void Shift()
    {
        --size;
        std::memmove(buffer, buffer + 1U, size);
    }
};
}
#endif
