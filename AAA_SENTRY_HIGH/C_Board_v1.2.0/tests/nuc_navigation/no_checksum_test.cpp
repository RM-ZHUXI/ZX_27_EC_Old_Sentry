// 历史文件名保留。用正式 CDC 桥接、解析器和快照测试 V2，桌面不访问电机。
#include "mod_nuc_communication.h"
#include "mod_vision_usb_protocol.h"
#include "task_config.h"
#include <array>
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <limits>

static_assert(USER_TASK_ENABLE_NUC_NAVIGATION && !USER_TASK_ENABLE_USB_AIM_SP,
              "Build this test with USER_TASK_USB_MODE=0 or 2");
static uint32_t tick;
uint32_t HAL_GetTick() { return tick; }

using Nav = std::array<uint8_t, 17>;
using Aim = std::array<uint8_t, 30>;

// 独立按位计算 CRC，不依赖固件的查找表和追加函数。
template<class Packet> void seal(Packet &p)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < p.size() - 2; ++i)
    {
        crc ^= p[i];
        for (int j = 0; j < 8; ++j)
            crc = (crc >> 1) ^ ((crc & 1) ? 0x8408U : 0U);
    }
    p[p.size()-2] = uint8_t(crc);
    p.back() = uint8_t(crc >> 8);
}

Nav nav(float x, float y, float z)
{
    Nav p = {0xA5, 2, 4};
    VisionUsbProtocol::WriteFloat(p.data()+3, x);
    VisionUsbProtocol::WriteFloat(p.data()+7, y);
    VisionUsbProtocol::WriteFloat(p.data()+11, z);
    seal(p);
    return p;
}

Aim aim(uint8_t mode)
{
    Aim p = {0xA5, 1, 4, mode};
    for (int i=0; i<6; ++i)
        VisionUsbProtocol::WriteFloat(p.data()+4+4*i, (i+1)*0.125f);
    seal(p);
    return p;
}

template<class Packet> void feed(const Packet &p) { NUC_V2_USB_Rx(p.data(), p.size()); }

int main()
{
    Class_NUC_Navigation n;
    Class_NUC_Communication link;
    Struct_NUC_Navigation_Snapshot s;
    Struct_NUC_Aim_Command a;
    uint32_t rx = 0;
    auto nav_ok = [&]() { return n.Read_Snapshot(&s, USER_TASK_NUC_NAVIGATION_TIMEOUT_MS); };
    auto aim_ok = [&]() { return link.Read_Aim(a,tick,USER_TASK_USB_AUTOAIM_TIMEOUT_MS,rx); };
    const Nav zero = {0xA5,2,4,0,0,0,0,0,0,0,0,0,0,0,0,0x2D,0x3A};
    const Nav v = nav(1.25f,-2.0f,0.5f);
    const Aim t = aim(1);
    assert(zero == nav(0,0,0));
    feed(v); // 早于 Robot.Init 的回调
    link.Init(n);
    assert(!nav_ok() && !aim_ok());
    NUC_V2_USB_Rx(nullptr, 1U);
    NUC_V2_USB_Rx(v.data(), 0U);
    const std::array<uint8_t,15> old = {0xA5,0xCD,0xCC,0xCC,0x3D,0xCD,0xCC,0xCC,0x3D,0,0,0,0,0xE9,5};
    feed(old);
    assert(!nav_ok() && !aim_ok());

    // 自瞄+导航+导航共 64 字节，遍历每一个切分点。
    std::array<uint8_t,64> pair{};
    std::copy(t.begin(),t.end(),pair.begin());
    std::copy(zero.begin(),zero.end(),pair.begin()+30);
    std::copy(v.begin(),v.end(),pair.begin()+47);
    for (size_t i=0; i<=pair.size(); ++i)
    {
        NUC_V2_USB_Reset();
        const auto before = n.Valid_Frame_Count;
        const auto seen = link.Aim_Valid_Count;
        NUC_V2_USB_Rx(pair.data(),i);
        assert(nav_ok() == (i>=47));
        assert(aim_ok() == (USER_TASK_ENABLE_USB_FUSION && i>=30));
        NUC_V2_USB_Rx(pair.data()+i,pair.size()-i);
        assert(nav_ok() && n.Valid_Frame_Count==before+2);
        assert(s.vx_mps==1.25f && s.vy_mps==-2.0f && s.big_yaw_rate_rad_s==0.5f);
        assert(link.Aim_Valid_Count==seen+USER_TASK_ENABLE_USB_FUSION);
    }
    assert(aim_ok()==bool(USER_TASK_ENABLE_USB_FUSION));
#if USER_TASK_ENABLE_USB_FUSION
    assert(a.yaw==0.125f && a.yaw_vel==0.25f && a.yaw_acc==0.375f);
    assert(a.pitch==0.5f && a.pitch_vel==0.625f && a.pitch_acc==0.75f);
    assert(a.Requests_Control() && !a.Requests_Fire());
    feed(aim(2)); assert(aim_ok() && a.Requests_Control() && a.Requests_Fire());
    feed(aim(1)); assert(aim_ok() && a.Requests_Control() && !a.Requests_Fire());
    feed(aim(0)); assert(aim_ok() && !a.Requests_Control() && !a.Requests_Fire());
    feed(aim(2)); feed(aim(3));
    assert(!aim_ok() && !a.Requests_Fire() && nav_ok());
    for (unsigned i=0; i<6; ++i)
    {
        Aim bad = aim(2);
        VisionUsbProtocol::WriteFloat(bad.data()+4+i*4,std::numeric_limits<float>::infinity());
        seal(bad); feed(t); feed(bad);
        assert(!aim_ok() && nav_ok());
    }
#else
    assert(link.Ignored_Aim_Count==65 && link.Aim_Valid_Count==0);
    Aim embedded = aim(2);
    std::copy(zero.begin(),zero.end(),embedded.begin()+4);
    seal(embedded); NUC_V2_USB_Reset(); feed(embedded);
    assert(!nav_ok() && !aim_ok());
#endif

    // 有效载荷或 CRC 出现 A5，噪声、未知命令、丢字节和坏 CRC 后重新同步。
    NUC_V2_USB_Reset();
    Nav special = v;
    special[3] = 0xA5;
    for (unsigned i=0; i<256; ++i)
    {
        special[7]=uint8_t(i); seal(special);
        if (special[15]==0xA5 || special[16]==0xA5) break;
    }
    assert(special[15]==0xA5 || special[16]==0xA5);
    const std::array<uint8_t,6> noise = {1,2,0xA5,0xff,0,0xA5};
    feed(noise);
    for (uint8_t b:special) NUC_V2_USB_Rx(&b,1);
    assert(nav_ok() && link.Unknown_Command_Count>0);
    Nav bad = zero; bad[4] ^= 1;
    tick=8; feed(bad);
    assert(nav_ok() && s.last_rx_tick==0U && link.CRC_Error_Count>0U);
    NUC_V2_USB_Rx(t.data(),13U);
    feed(v); // 13 B 破损自瞄帧后紧跟一帧完整导航
    assert(nav_ok() && s.vx_mps==1.25f && s.last_rx_tick==8);
    feed(nav(5,-5,3)); feed(nav(-5,5,-3));
    const auto accepted = n.Valid_Frame_Count;
    tick=12;
    for (unsigned i=0; i<3; ++i)
    {
        const float limit = i==2 ? 3.0f : 5.0f;
        const float inf = std::numeric_limits<float>::infinity();
        for (float x:{inf,-inf,std::numeric_limits<float>::quiet_NaN(),limit+.1f,-limit-.1f})
        {
            float axes[3]={};
            axes[i]=x;
            feed(nav(axes[0],axes[1],axes[2]));
        }
    }
    assert(n.Valid_Frame_Count==accepted && n.Value_Error_Count==15);
    assert(nav_ok() && s.last_rx_tick==8 && s.big_yaw_rate_rad_s==-3.0f);

    // 独立超时，含 tick 回绕，坏包不能续期。
    tick=0xfffffff0U; feed(t); feed(v);
    tick+=80; feed(zero);
    assert(aim_ok()==bool(USER_TASK_ENABLE_USB_FUSION));
    ++tick;
    Aim corrupt=aim(2); corrupt[29]^=1; feed(corrupt);
    assert(!aim_ok() && nav_ok());
    tick+=99; feed(t); assert(nav_ok() && n.Data_Age_Ms==100);
    ++tick; feed(bad); assert(!nav_ok() && n.Data_Age_Ms==101);
    assert(aim_ok()==bool(USER_TASK_ENABLE_USB_FUSION));

    feed(v); NUC_V2_USB_Rx(v.data(),9); NUC_V2_USB_Reset();
    NUC_V2_USB_Rx(v.data()+9,8);
    assert(!nav_ok() && !aim_ok());
    NUC_V2_USB_Rx(v.data(),9); tick+=101; NUC_V2_USB_Rx(v.data()+9,8);
    assert(!nav_ok() && link.Partial_Timeout_Count==1);
    feed(v); assert(nav_ok() && !aim_ok());
    std::printf("PASS: USB mode %u, V2 stream, validation, timeout and reset\n", unsigned(USER_TASK_USB_MODE));
}
