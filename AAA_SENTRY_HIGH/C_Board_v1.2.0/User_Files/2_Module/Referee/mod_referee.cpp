/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_referee.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "mod_referee.h"

// [CN] 静态指针，用于回调函数中访问具体的类实例
static Class_Referee* Global_Referee_Instance = nullptr;

// [CN] 驱动层所需的回调函数桥接
static void Referee_Bridge_Callback(uint8_t* buf, uint16_t len) {
    if (Global_Referee_Instance) Global_Referee_Instance->UART_RxCpltCallback(buf, len);
}


// --- 类实现 ---
void Class_Referee::Init(UART_HandleTypeDef *huart) {
    Rx_Used = 0;
    Global_Referee_Instance = this;
    UART_Obj = UART_Init(huart, Referee_Bridge_Callback, 512);
    /****多种模式*****/
    Class_FSM::Init(4, UI_Status_IDLE);
}

void Class_Referee::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length) {
    Data_Process(Rx_Data, Length);
}

void Class_Referee::TIM_Alive_PeriodElapsedCallback() {
    if (Flag == Pre_Flag) {
        // [CN] 离线处理：计数器没跳，说明一段时间没收到包了
        alive_flag = 0;
        if (Robot_ID != 0) {
            Robot_ID = 0;   // 清除 ID，UI 发送会自动拦截
            UI_Clear_All(); // 尝试清理屏幕（可选）
        }
    }
    else alive_flag = 1;
    Pre_Flag = Flag;
}

namespace {
struct RxTarget {
    void *data;
    uint16_t length;
};

// 协议表 1-5 的长度独立于本地结构体，防止字段调整或对齐变化造成错位。
template<uint16_t Length, typename T>
RxTarget Fixed(T &value) {
    static_assert(sizeof(T) == Length, "RoboMaster 2027 RX payload size mismatch");
    return {&value, Length};
}

RxTarget ReceiveTarget(Class_Referee &rx, uint16_t cmd) {
    switch (cmd) {
        case Referee_CMD_ID_Game_Status: return Fixed<11>(rx.Game_Status);
        case Referee_CMD_ID_Game_Result: return Fixed<1>(rx.Game_Result);
        case Referee_CMD_ID_Game_Robot_HP: return Fixed<24>(rx.Robot_HP);
        case Referee_CMD_ID_Event_Data: return Fixed<8>(rx.Event_Data);
        case Referee_CMD_ID_Warning: return Fixed<3>(rx.Warning_Data);
        case Referee_CMD_ID_Dart_Info: return Fixed<3>(rx.Dart_Info);
        case Referee_CMD_ID_Robot_Status: return Fixed<17>(rx.Robot_Status);
        case Referee_CMD_ID_Power_Heat: return Fixed<14>(rx.Power_Heat);
        case Referee_CMD_ID_Robot_Pos: return Fixed<12>(rx.Robot_Pos);
        case Referee_CMD_ID_Robot_Buff: return Fixed<7>(rx.Robot_Buff);
        case Referee_CMD_ID_Hurt_Data: return Fixed<7>(rx.Hurt_Data);
        case Referee_CMD_ID_Shoot_Data: return Fixed<7>(rx.Shoot_Data);
        case Referee_CMD_ID_Ammo_Remain: return Fixed<8>(rx.Ammo_Remain);
        case Referee_CMD_ID_RFID_Status: return Fixed<6>(rx.RFID_Status);
        case Referee_CMD_ID_Dart_Client_Cmd: return Fixed<6>(rx.Dart_Status);
        case Referee_CMD_ID_Ground_Robot_Pos: return Fixed<40>(rx.Robot_Position);
        case Referee_CMD_ID_Radar_Mark_Data: return Fixed<2>(rx.Radar_Mark);
        case Referee_CMD_ID_Sentry_Decision: return Fixed<14>(rx.Sentry_Data);
        case Referee_CMD_ID_Radar_Decision: return Fixed<8>(rx.Radar_Data);
        case Referee_CMD_ID_Client_Minimap: return Fixed<12>(rx.Client_Minimap);
        case Referee_CMD_ID_Terminal_Command: return Fixed<60>(rx.Terminal_Command);
        default: return {nullptr, 0};
    }
}

uint16_t ReadLE16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}
} // namespace

void Class_Referee::Data_Process(uint8_t *pData, uint16_t Len) {
    if (pData == nullptr) return;
    constexpr uint16_t overhead = 9; // 帧头 5 + 命令码 2 + CRC16 2
    constexpr uint16_t interaction_header = 6;
    static_assert(sizeof(Interaction) == 118, "0x0301 maximum payload");
    static_assert(sizeof(Rx_Frame) == sizeof(Interaction) + overhead, "RX buffer size");

    // DMA 回调边界与帧边界无关。每轮填满或用完输入，再挪动尾部的半帧。
    while (Len != 0) {
        const uint16_t free_bytes = sizeof(Rx_Frame) - Rx_Used;
        const uint16_t count = Len < free_bytes ? Len : free_bytes;
        memcpy(Rx_Frame + Rx_Used, pData, count);
        Rx_Used += count;
        pData += count;
        Len -= count;

        uint16_t offset = 0;
        while (offset < Rx_Used) {
            uint8_t *frame = Rx_Frame + offset;
            const uint16_t available = Rx_Used - offset;
            if (frame[0] != 0xA5) { ++offset; continue; }
            if (available < 5) break;
            if (!CRCUtility::VerifyCRC8(frame, 5)) { ++offset; continue; }

            // 先限幅再加开销，防止 16 位帧长溢出。坏头逐字节重新找 SOF。
            const uint16_t length = ReadLE16(frame + 1);
            if (length > sizeof(Rx_Frame) - overhead) { ++offset; continue; }
            if (available < 7) break;
            const uint16_t cmd = ReadLE16(frame + 5);
            const uint16_t total = length + overhead;
            const bool interaction = cmd == Referee_CMD_ID_INTERACTION;
            const RxTarget target = ReceiveTarget(*this, cmd);
            const bool valid_length = interaction ? length >= interaction_header
                                                  : target.data != nullptr && length == target.length;
            if (available < total) {
                if (valid_length) break;
                ++offset; // 不为不支持的命令或非法长度等待后续数据
                continue;
            }
            if (!CRCUtility::VerifyCRC16(frame, total)) {
                ++offset;
                continue;
            }
            offset += total;
            if (!valid_length) continue;

            const uint8_t *payload = frame + 7;
            if (interaction) {
                // 只缓存机器人间开放的子内容，短包清除上一帧尾部。
                const uint16_t sub_id = ReadLE16(payload);
                if (sub_id < 0x0200 || sub_id > 0x02FF) continue;
                memcpy(&Interaction, payload, length);
                Interaction_User_Length = length - interaction_header;
                memset(Interaction.user_data + Interaction_User_Length, 0,
                       sizeof(Interaction.user_data) - Interaction_User_Length);
            } else {
                memcpy(target.data, payload, target.length);
                if (cmd == Referee_CMD_ID_Robot_Status) Robot_ID = Robot_Status.Robot_ID;
            }
            ++Flag; // 只有成功写入的完整帧才计数
        }
        Rx_Used -= offset;
        if (offset != 0 && Rx_Used != 0) memmove(Rx_Frame, Rx_Frame + offset, Rx_Used);
    }
}

/**
 * @brief 动态 UI 刷新逻辑实现 (MODIFY 指令)
 */
void Class_Referee::Refresh_Dynamic_UI() {

}
/**
 * @brief 静态 UI 刷新逻辑实现 (ADD 指令)
 * @note 这里的图形名（索引）必须和动态刷新时一致
 */
void Class_Referee::UI_Static_Init_Logic() {

}
