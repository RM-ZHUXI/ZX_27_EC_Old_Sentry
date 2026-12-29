/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_referee_ui.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "mod_referee_ui.h"
#include "alg_crc.h" // 引用你的 alg 层 CRC


/**
 * @brief UI 状态机核心调度 (适配 Loop 运行版本)
 * @note 逻辑：不再依赖循环次数，改为依赖 HAL_GetTick() 绝对时间戳
 */
void Class_UI_Base::TIM_Calculate_PeriodElapsedCallback() {
    // 1. 获取系统当前时间戳
    uint32_t now = HAL_GetTick();

    // 2. 离线或 IDLE 拦截
    if (Now_Status_Serial == UI_Status_IDLE || Robot_ID == 0) return;

    // 3. 静态 UI 重发阶段 (5Hz 频率)
    if (!Static_UI_Finished) {
        // 使用间隔计时器，每 200ms 执行一次
        if (now - Static_Resend_Timer >= 200) {
            UI_Static_Init_Logic(); // 调用子类 ADD 逻辑
            Static_Send_Counter++;
            Static_Resend_Timer = now; // 更新上次发送时间

            // 重发 5 次（约 1 秒时间）后，认为加载成功
            if (Static_Send_Counter >= 5) {
                Static_UI_Finished = true;
            }
        }
    }
    // 4. 动态数据刷新阶段 (10Hz 频率)
    else {
        // 使用内部变量控制频率，每 100ms 执行一次
        // 注意：这里复用了静态计时器变量名，或者你可以新创一个 Dynamic_Timer
        static uint32_t dynamic_refresh_timer = 0;
        if (now - dynamic_refresh_timer >= 100) {
            Refresh_Dynamic_UI(); // 调用子类 MODIFY 逻辑
            dynamic_refresh_timer = now;
        }
    }
}



void Class_UI_Base::On_Enter(uint8_t status) {
    // 切换状态瞬间，重置所有重发和计时变量
    Static_UI_Finished = false;
    Static_Send_Counter = 0;

    // 关键：将计时器设为当前时间，确保护发第一个包
    Static_Resend_Timer = HAL_GetTick();

    if (status == UI_Status_IDLE) {
        UI_Clear_All();
        Static_UI_Finished = true; // IDLE 不需要重发
    }
}

void Class_UI_Base::On_Exit(uint8_t status) {
    // 退出时不再需要重发，直接清理
    Static_UI_Finished = false;
}




void Class_UI_Base::Pack_And_Send_UI(uint16_t sub_cmd, uint8_t* payload, uint16_t payload_len) {
    if (UART_Obj == nullptr || Robot_ID == 0) return;

    uint16_t interaction_len = 6 + payload_len; 
    uint16_t total_len = 9 + interaction_len;

    Tx_Buffer[0] = 0xA5;
    Tx_Buffer[1] = interaction_len & 0xFF;
    Tx_Buffer[2] = (interaction_len >> 8) & 0xFF;
    Tx_Buffer[3] = Sequence++;
    CRCUtility::AppendCRC8(Tx_Buffer, 5);

    uint16_t cmd_id = 0x0301;
    memcpy(&Tx_Buffer[5], &cmd_id, 2);
    memcpy(&Tx_Buffer[7], &sub_cmd, 2);
    
    uint16_t sender_id = (uint16_t)Robot_ID;
    uint16_t receiver_id = sender_id + 0x0100; 
    memcpy(&Tx_Buffer[9], &sender_id, 2);
    memcpy(&Tx_Buffer[11], &receiver_id, 2);

    memcpy(&Tx_Buffer[13], payload, payload_len);
    CRCUtility::AppendCRC16(Tx_Buffer, total_len);

    HAL_UART_Transmit(UART_Obj->huart, Tx_Buffer, total_len, 20);
}

void Class_UI_Base::Draw_Line(uint8_t op, uint8_t layer, const char name[3], uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint8_t color) {
    Struct_Referee_Graphic_Config g{};
    memcpy(g.figure_name, name, 3);
    g.operate_type = op; g.figure_type = UI_Fig_Line;
    g.layer = layer; g.color = color; g.width = 2;
    g.start_x = x1; g.start_y = y1;
    g.data.bits.details_d = x2; g.data.bits.details_e = y2; // 使用 bits 访问
    Pack_And_Send_UI(0x0101, (uint8_t*)&g, 15);
}

void Class_UI_Base::Draw_Rectangle(uint8_t op, uint8_t layer, const char name[3], uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint8_t color) {
    Struct_Referee_Graphic_Config g{};
    memcpy(g.figure_name, name, 3);
    g.operate_type = op; g.figure_type = UI_Fig_Rect;
    g.layer = layer; g.color = color; g.width = 2;
    g.start_x = x1; g.start_y = y1;
    g.data.bits.details_d = x2; g.data.bits.details_e = y2;
    Pack_And_Send_UI(0x0101, (uint8_t*)&g, 15);
}

void Class_UI_Base::Draw_Float(uint8_t op, uint8_t layer, const char name[3], uint16_t x, uint16_t y, float val, uint8_t color, uint16_t size) {
    Struct_Referee_Graphic_Config g{};
    memcpy(g.figure_name, name, 3);
    g.operate_type = op; g.figure_type = UI_Fig_Float;
    g.layer = layer; g.color = color; g.width = 2;
    g.start_x = x; g.start_y = y; g.details_a = size; 

    // 使用 union 的 full_value 直接赋值，彻底解决取地址报错
    g.data.full_value = (int32_t)(val * 1000.0f); 

    Pack_And_Send_UI(0x0101, (uint8_t*)&g, 15);
}

void Class_UI_Base::Draw_Int(uint8_t op, uint8_t layer, const char name[3], uint16_t x, uint16_t y, int32_t val, uint8_t color, uint16_t size) {
    Struct_Referee_Graphic_Config g{};
    memcpy(g.figure_name, name, 3);
    g.operate_type = op; g.figure_type = UI_Fig_Int;
    g.layer = layer; g.color = color; g.width = 2;
    g.start_x = x; g.start_y = y; g.details_a = size;
    
    g.data.full_value = val;

    Pack_And_Send_UI(0x0101, (uint8_t*)&g, 15);
}

void Class_UI_Base::Draw_String(uint8_t op, uint8_t layer, const char name[3], uint16_t x, uint16_t y, const char* str, uint8_t color, uint16_t size) {
    uint8_t payload[45]; 
    Struct_Referee_Graphic_Config g{};
    memcpy(g.figure_name, name, 3);
    g.operate_type = op; g.figure_type = UI_Fig_Char;
    g.layer = layer; g.color = color; g.width = 2;
    g.start_x = x; g.start_y = y;
    g.details_a = size; 
    g.details_b = strlen(str); 

    memcpy(payload, &g, 15);
    memset(payload + 15, 0, 30);
    strncpy((char*)payload + 15, str, 29); // 留一个字节给 \0

    Pack_And_Send_UI(0x0110, payload, 45);
}


void Class_UI_Base::UI_Clear_Layer(uint8_t layer) {
    uint8_t data[2] = {1, layer}; 
    Pack_And_Send_UI(0x0100, data, 2);
}

void Class_UI_Base::UI_Clear_All() {
    uint8_t data[2] = {2, 0}; 
    Pack_And_Send_UI(0x0100, data, 2);
}
