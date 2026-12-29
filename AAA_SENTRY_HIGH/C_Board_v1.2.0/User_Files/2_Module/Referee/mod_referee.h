/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_referee.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

/**
 * @file dvc_referee.h
 * @author Senior RM Technical Lead
 * @brief RoboMaster 2027 通信协议 V1.0.0 接收数据
 */

#ifndef MOD_REFEREE_H
#define MOD_REFEREE_H

#include "drv_usart.h"
#include <cstdint>
#include <cstring>

#include "mod_referee_ui.h"
#include "alg_crc.h"
#pragma pack(1) // [CN] 强制 1 字节对齐，严防位域和结构体偏移错误

// --- 命令 ID 枚举 (手册 1.2 节) ---
enum Enum_Referee_Command_ID : uint16_t {
    Referee_CMD_ID_Game_Status          = 0x0001,
    Referee_CMD_ID_Game_Result          = 0x0002,
    Referee_CMD_ID_Game_Robot_HP        = 0x0003,
    Referee_CMD_ID_Event_Data           = 0x0101,
    //Referee_CMD_ID_Supply_Action        = 0x0102,  v1.2 改动
    Referee_CMD_ID_Warning              = 0x0104,
    Referee_CMD_ID_Dart_Info            = 0x0105,
    Referee_CMD_ID_Robot_Status         = 0x0201,
    Referee_CMD_ID_Power_Heat           = 0x0202,
    Referee_CMD_ID_Robot_Pos            = 0x0203,
    Referee_CMD_ID_Robot_Buff           = 0x0204,
    Referee_CMD_ID_Hurt_Data            = 0x0206,
    Referee_CMD_ID_Shoot_Data           = 0x0207,
    Referee_CMD_ID_Ammo_Remain          = 0x0208,
    Referee_CMD_ID_RFID_Status          = 0x0209,
    Referee_CMD_ID_Dart_Client_Cmd      = 0x020A,
    Referee_CMD_ID_Ground_Robot_Pos     = 0x020B,
    Referee_CMD_ID_Radar_Mark_Data      = 0x020C,
    Referee_CMD_ID_Sentry_Decision      = 0x020D,
    Referee_CMD_ID_Radar_Decision       = 0x020E,
    Referee_CMD_ID_INTERACTION          = 0x0301,
    Referee_CMD_ID_Client_Minimap      = 0x0303,
    Referee_CMD_ID_Terminal_Command    = 0x0311,
};

// --- UI 交互子命令 ID ---
enum Enum_Referee_Interaction_ID : uint16_t {
    Referee_Inter_UI_Delete         = 0x0100,
    Referee_Inter_UI_Graphic_1      = 0x0101,
    Referee_Inter_UI_Graphic_2      = 0x0102,
    Referee_Inter_UI_Graphic_5      = 0x0103,
    Referee_Inter_UI_Graphic_7      = 0x0104,
    Referee_Inter_UI_String         = 0x0110,
};

// --- 2027 协议接收结构，按数据段偏移排列 ---

// --- 飞镖发射口状态数据 (0x020A) 3Hz---
struct Struct_Referee_Rx_Dart_Status {
    uint8_t dart_launch_opening_status; // 1:关闭, 2:正在开启/关闭, 0:开启
    uint8_t reserved;
    uint16_t target_change_time;
    uint16_t latest_launch_cmd_time;
};

// --- 己方飞镖数据 (0x0105) 1Hz---
struct Struct_Referee_Rx_Dart_Info {
    uint8_t dart_remaining_time;
    uint16_t dart_info;
};


// --- 比赛数据 (0x0001) 1Hz---
struct Struct_Referee_Rx_Game_Status {
    uint8_t Game_Type : 4;
    uint8_t Game_Progress : 4;
    uint16_t Stage_Remain_Time;
    uint64_t Sync_Time_Stamp; // 2026 协议更新为 8 字节
};

// --- 比赛结果数据 (0x0002) ---
struct Struct_Referee_Rx_Game_Result {
    uint8_t Winner;
};

// 0x0003 3 Hz，R/B 表示开局时的阵地，伤害差允许为负。
struct Struct_Referee_Rx_Game_Robot_HP {
    uint16_t ally_1_robot_HP;
    uint16_t reserved;
    uint16_t ally_3_robot_HP;
    uint16_t ally_4_robot_HP;
    int16_t damage_difference;
    uint16_t ally_7_robot_HP;
    uint16_t outpost_R_HP;
    uint16_t ally_base_HP;
    uint16_t outpost_B_HP;
    uint16_t enemy_base_HP;
    uint16_t ally_control_degree;
    uint16_t enemy_control_degree;
};

// --- 比赛场地数据 (0x0101) 1Hz---
struct Struct_Referee_Rx_Event_Data {
    uint32_t event_data;
    uint32_t event_data_2; // RMUL 中央控制区激活 bit 24~25，控制 bit 26~27
};

// --- 比赛判罚数据 (0x0104) 1Hz---
struct Struct_Referee_Rx_Warning_Data {
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
};

// --- 机器人性能体系数据 (0x0201) 10Hz---
struct Struct_Referee_Rx_Robot_Status {
    uint8_t Robot_ID;
    uint8_t Robot_Level;
    uint16_t Current_HP;
    uint16_t Maximum_HP;
    uint16_t Shooter_Barrel_Cooling_Value;
    uint16_t Shooter_Barrel_Heat_Limit;
    uint16_t Chassis_Power_Limit; /************底盘功率上限*************/
    float bullet_speed_limit; // m/s
    uint8_t Power_Gimbal_Output : 1;
    uint8_t Power_Chassis_Output : 1;
    uint8_t Power_Shooter_Output : 1;
    uint8_t Reserved : 5;
};

// --- 实时底盘缓冲能量和射击热量数据 (0x0202)  10Hz---
struct Struct_Referee_Rx_Power_Heat {
    uint16_t Reserved1;
    uint16_t Reserved2;
    float Reserved3;
    uint16_t Buffer_Energy; /************缓冲能量*************/
    uint16_t Shooter_17mm_1_Heat;
    uint16_t Shooter_42mm_Heat;
};

// --- 机器人位置数据 (0x0203) 1Hz---
struct Struct_Referee_Rx_Robot_Pos {
    float x;
    float y;
    float angle;
};

// --- 机器人增益 (0x0204) 3Hz ---
struct Struct_Referee_Rx_Robot_Buff {
    uint8_t recovery_buff;
    uint16_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
};

// --- 伤害状态数据 (0x0206) ---
struct Struct_Referee_Rx_Hurt_Data {
    uint8_t armor_id : 4;
    uint8_t hurt_type : 4;
    uint16_t hit_sequence;
    int16_t hit_position_x; // mm，检测面左下角为原点
    int16_t hit_position_y;
};

// --- 实时发射数据 (0x0207) ---
struct Struct_Referee_Rx_Shoot_Data {
    uint8_t bullet_type;
    uint8_t shooter_number;
    uint8_t launching_frequency;
    float initial_speed;
};

// --- 允许发弹量 (0x0208) 10Hz---
struct Struct_Referee_Rx_Ammo_Remain {
    uint16_t shooter_17mm_1_remain;
    uint16_t shooter_42mm_remain;
    uint16_t coin_remain;
    uint16_t projectile_allowance_fortress;
};

// --- 机器人 RFID 模块状态 (0x0209) 3Hz---
struct Struct_Referee_Rx_RFID_Status {
    uint32_t rfid_status;
    uint16_t rfid_status_2;
};

// --- 地面机器人位置数据 (0x020B) 1Hz---
struct Struct_Referee_Rx_Robot_Position {
    float heavy_1_x;
    float heavy_1_y;
    uint8_t reserved_2[8];
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    uint8_t reserved_5[8];
};

// --- 雷达标记进度数据 (0x020C) 1Hz---
struct Struct_Referee_Rx_Radar_Mark {
    uint16_t mark_progress;
};

// --- 哨兵自主决策信息同步 (0x020D) 1Hz---
struct Struct_Referee_Rx_Sentry_Data {
    uint32_t sentry_info;
    uint16_t sentry_info_2; // bit 12~13 基础姿态，bit 15 强化标志
    uint64_t sentry_info_3; // 低到高依次为进攻、防御、移动、保留和对应的强化时长，每项 1 字节，秒
};

// --- 雷达自主决策信息同步 (0x020E) 1Hz---
struct Struct_Referee_Rx_Radar_Data {
    uint8_t radar_info;
    uint8_t radar_info_2;
    uint16_t fortify_center_x; // mm
    uint16_t fortify_center_y; // mm
    uint16_t fortify_radius;   // mm
};

// 表 1-35 小地图下发指令，坐标单位 m。
struct Struct_Referee_Rx_Client_Minimap {
    float target_position_x;
    float target_position_y;
    uint8_t cmd_keyboard;
    uint8_t target_robot_id;
    uint16_t cmd_source;
};

// 表 1-25 机器人间交互，长度由 data_length 减去 6 字节交互头得到。
struct Struct_Referee_Rx_Interaction {
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[112];
};

// 表 1-40 图传链路下行，内容由自定义终端约定。
struct Struct_Referee_Rx_Terminal {
    uint8_t data[60];
};

class Class_Referee : public Class_UI_Base{
public:
    void Init(UART_HandleTypeDef *huart);
    void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);
    void TIM_Alive_PeriodElapsedCallback();

    // 实现 UI 层要求的逻辑
    void UI_Static_Init_Logic() override;
    void Refresh_Dynamic_UI() override;

    // 全量公共数据
    Struct_Referee_Rx_Game_Status      Game_Status{};
    Struct_Referee_Rx_Game_Result      Game_Result{};
    Struct_Referee_Rx_Game_Robot_HP    Robot_HP{};
    Struct_Referee_Rx_Event_Data       Event_Data{};
    Struct_Referee_Rx_Robot_Status     Robot_Status{};
    Struct_Referee_Rx_Power_Heat       Power_Heat{};
    Struct_Referee_Rx_Robot_Pos        Robot_Pos{};
    Struct_Referee_Rx_Robot_Buff       Robot_Buff{};
    Struct_Referee_Rx_Hurt_Data        Hurt_Data{};
    Struct_Referee_Rx_Shoot_Data       Shoot_Data{};
    Struct_Referee_Rx_Ammo_Remain      Ammo_Remain{};
    Struct_Referee_Rx_RFID_Status      RFID_Status{};
    Struct_Referee_Rx_Warning_Data     Warning_Data{};
    Struct_Referee_Rx_Robot_Position   Robot_Position{};
    Struct_Referee_Rx_Radar_Mark       Radar_Mark{};
    Struct_Referee_Rx_Sentry_Data      Sentry_Data{};
    Struct_Referee_Rx_Radar_Data       Radar_Data{};

    Struct_Referee_Rx_Dart_Status      Dart_Status{};
    Struct_Referee_Rx_Dart_Info        Dart_Info{};
    Struct_Referee_Rx_Client_Minimap Client_Minimap{};
    Struct_Referee_Rx_Interaction Interaction{};
    uint16_t Interaction_User_Length = 0;
    Struct_Referee_Rx_Terminal Terminal_Command{};

protected:

    void Data_Process(uint8_t *pData, uint16_t Len);
    // 常规链路最长 118 字节数据 + 9 字节开销。跨回调保留未收齐的帧。
    uint8_t Rx_Frame[127]{};
    uint16_t Rx_Used = 0;
    uint32_t Flag = 0, Pre_Flag = 0;
    uint8_t alive_flag = 0;
};

#pragma pack()
#endif
