/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_referee_ui.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef MOD_REFEREE_UI_H
#define MOD_REFEREE_UI_H

#include "alg_fsm.h"
#include "drv_usart.h"
#include <cstdint>
#include <cstring>

#pragma pack(1)

// --- 状态与常量定义保持一致 ---
enum Enum_UI_Status : uint8_t
{
    UI_Status_IDLE = 0, UI_Status_NORMAL, UI_Status_SNIPER, UI_Status_DART
};

enum Enum_Referee_UI_Operate : uint8_t
{
    UI_Op_None = 0, UI_Op_Add = 1, UI_Op_Modify = 2, UI_Op_Delete = 3
};

enum Enum_Referee_UI_Figure : uint8_t
{
    UI_Fig_Line = 0, UI_Fig_Rect = 1, UI_Fig_Circle = 2, UI_Fig_Oval = 3, UI_Fig_Arc = 4, UI_Fig_Float = 5, UI_Fig_Int = 6, UI_Fig_Char = 7
};

enum Enum_Referee_UI_Color : uint8_t
{
    UI_Color_Main = 0, UI_Color_Yellow = 1, UI_Color_Green = 2, UI_Color_Orange = 3, UI_Color_Pink = 5, UI_Color_White = 8
};

/**
 * @brief 改进型图形配置结构体 (使用 union 规避位域地址报错)
 */
struct Struct_Referee_Graphic_Config {
    uint8_t figure_name[3];
    uint32_t operate_type : 3;
    uint32_t figure_type : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t details_a : 9;
    uint32_t details_b : 9;
    uint32_t width : 10;
    uint16_t start_x : 11;
    uint16_t start_y : 11;

    // 关键优化：使用联合体覆盖最后 32 位
    union {
        struct {
            uint32_t details_c : 10;
            uint32_t details_d : 11;
            uint32_t details_e : 11;
        } bits;
        int32_t  full_value; // 用于 Float 和 Int 直接赋值
    } data;
};

class Class_UI_Base : public Class_FSM {
public:
    virtual ~Class_UI_Base() = default;

    void TIM_Calculate_PeriodElapsedCallback() override;

    void Draw_Line(uint8_t op, uint8_t layer, const char name[3], uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint8_t color);
    void Draw_Rectangle(uint8_t op, uint8_t layer, const char name[3], uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint8_t color);
    void Draw_Float(uint8_t op, uint8_t layer, const char name[3], uint16_t x, uint16_t y, float val, uint8_t color, uint16_t size);
    void Draw_Int(uint8_t op, uint8_t layer, const char name[3], uint16_t x, uint16_t y, int32_t val, uint8_t color, uint16_t size);
    void Draw_String(uint8_t op, uint8_t layer, const char name[3], uint16_t x, uint16_t y, const char* str, uint8_t color, uint16_t size);

    void UI_Clear_Layer(uint8_t layer);
    void UI_Clear_All();


    // --- 强制子类实现的 UI 方案 ---
    virtual void UI_Static_Init_Logic() = 0;   // 子类在此函数中写所有的 ADD 绘图指令
    virtual void Refresh_Dynamic_UI() = 0;      // 子类在此函数中写所有的 MODIFY 绘图指令

protected:
    void On_Enter(uint8_t status) override;
    void On_Exit(uint8_t status) override;

    void Pack_And_Send_UI(uint16_t sub_cmd, uint8_t* payload, uint16_t payload_len);

    // --- 关键重发逻辑变量 ---
    bool Static_UI_Finished = false;    // 静态 UI 发送完成标志
    uint16_t Static_Send_Counter = 0;   // 已发送次数计数
    uint32_t Static_Resend_Timer = 0;   // 重发时间间隔控制


    Struct_UART_Manage_Object *UART_Obj = nullptr;
    uint8_t Tx_Buffer[256];
    uint8_t Sequence = 0;
    uint8_t Robot_ID = 0;
};

#pragma pack()
#endif