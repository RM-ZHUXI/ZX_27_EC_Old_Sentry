/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_Serial_Debug.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "mod_Serial_Debug.h"
#include "mod_Dji_Motor.h"
#include "ita_robot.h"

Class_Serial_Debug Serial_Debug_Object;
extern Motor_Dji_3508 Motor_3508; // 外部引用你的电机对象

const uint8_t FRAME_TAIL[4] = {0x00, 0x00, 0x80, 0x7F};

// -------------------------------------------------------------------------
/**
 * @brief 初始化调试模块，对接 drv_usart
 */
void Class_Serial_Debug::Init(UART_HandleTypeDef *huart) {
    // 调用底层驱动初始化，注册 Lambda 回调
    UART_Obj = UART_Init(huart, [](uint8_t *Buffer, uint16_t Length) {
        Serial_Debug_Object.UART_RxCpltCallback(Buffer, Length);
    }, DEBUG_BUFFER_SIZE);
}

/**
 * @brief 接收回调：由 drv_usart 的中断处理逻辑调用
 */
void Class_Serial_Debug::UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length) {
    if (Length == 0 || Length > DEBUG_BUFFER_SIZE) return;

    // 这里直接处理，由于 drv_usart 使用了双缓冲，此时 Rx_Data 指向的是上一帧完整的缓冲区
    Process_Hex_Command(Rx_Data, Length);
}

// -------------------------------------------------------------------------
/**
 * @brief 核心发送逻辑
 * @note 调试信息通常非常密集，使用阻塞发送可确保日志顺序且不丢失。
 *       若改用底层 UART_Send_Data (DMA)，必须处理 DMA 忙状态检测。
 */
void Class_Serial_Debug::Send_Raw(const uint8_t *data, uint16_t len) {
    if (UART_Obj == nullptr || UART_Obj->huart == nullptr) return;

    // 调试串口建议使用阻塞发送，避免 DMA 还没发完缓冲区就被下一条日志覆盖
    HAL_UART_Transmit(UART_Obj->huart, (uint8_t *)data, len, 60);
}

// -------------------------------------------------------------------------
// 波形绘制与日志打印 (保持原有逻辑，优化调用)

void Class_Serial_Debug::Plot(int num, ...) {
    if (num > 10) num = 10;
    va_list args;
    va_start(args, num);
    int offset = 0;
    for (int i = 0; i < num; i++) {
        float val = (float)va_arg(args, double);
        if (offset + sizeof(float) < DEBUG_BUFFER_SIZE - 4) {
            memcpy(Tx_Buffer + offset, &val, sizeof(float));
            offset += sizeof(float);
        }
    }
    va_end(args);
    memcpy(Tx_Buffer + offset, FRAME_TAIL, 4);
    Send_Raw(Tx_Buffer, offset + 4);
}

void Class_Serial_Debug::Print_With_Label(const char *label, const char *format, va_list args) {
    int offset = snprintf((char *)Tx_Buffer, DEBUG_BUFFER_SIZE, "%s", label);
    if (offset < 0) return;
    if (offset >= DEBUG_BUFFER_SIZE) offset = DEBUG_BUFFER_SIZE - 1;

    int len = vsnprintf((char *)Tx_Buffer + offset, DEBUG_BUFFER_SIZE - offset, format, args);
    if (len < 0) return;

    int total = offset + len;
    if (total >= DEBUG_BUFFER_SIZE) {
        total = DEBUG_BUFFER_SIZE - 1;
        Tx_Buffer[total] = '\0';
    }

    // 自动补 CRLF；若接近缓存末尾，优先截断最后两个字符保证换行完整。
    if (total > 0 && Tx_Buffer[total - 1] != '\n') {
        if (total >= DEBUG_BUFFER_SIZE - 2) {
            total = DEBUG_BUFFER_SIZE - 3;
        }
        Tx_Buffer[total++] = '\r';
        Tx_Buffer[total++] = '\n';
    }
    Send_Raw(Tx_Buffer, static_cast<uint16_t>(total));
}

void Class_Serial_Debug::Log_Debug(const char *fmt, ...) { va_list a; va_start(a, fmt); Print_With_Label("[D] ", fmt, a); va_end(a); }
void Class_Serial_Debug::Log_Info(const char *fmt, ...)  { va_list a; va_start(a, fmt); Print_With_Label("[I] ", fmt, a); va_end(a); }
void Class_Serial_Debug::Log_Warn(const char *fmt, ...)  { va_list a; va_start(a, fmt); Print_With_Label("[W] ", fmt, a); va_end(a); }
void Class_Serial_Debug::Log_Error(const char *fmt, ...) { va_list a; va_start(a, fmt); Print_With_Label("[E] ", fmt, a); va_end(a); }
void Class_Serial_Debug::Printf(const char *fmt, ...)    { va_list a; va_start(a, fmt); Print_With_Label("", fmt, a); va_end(a); }

// -------------------------------------------------------------------------
// PID 调参逻辑

void Class_Serial_Debug::Bind_PID(uint8_t id, Class_PID *pid_obj) {
    if (id < MAX_DEBUG_PID_NUM) Bound_PIDs[id] = pid_obj;
}

void Class_Serial_Debug::Process_Hex_Command(uint8_t *data, uint16_t len) {
    // 基础校验：头 AA BB, 尾 CC DD, 长度至少 10
    if (len < 10 || data[0] != 0xAA || data[1] != 0xBB || data[8] != 0xCC || data[9] != 0xDD) return;

    uint8_t cmd = data[2];
    uint8_t id  = data[3];
    float val;
    memcpy(&val, &data[4], sizeof(float));

    if (id < MAX_DEBUG_PID_NUM && Bound_PIDs[id] != nullptr) {
        switch (cmd) {
            case 0x01: Robot.Booster.Motor_Feeder.Set_Target_Angle(val); break;
            case 0x02: Bound_PIDs[id]->Set_K_P(val); break;
            case 0x03: Bound_PIDs[id]->Set_K_I(val); break;
            case 0x04: Bound_PIDs[id]->Set_K_D(val); break;
            case 0x05: Bound_PIDs[id]->Set_Out_Max(val); break;
            case 0x06: Bound_PIDs[id]->Set_I_Out_Max(val); break;
        default: ;
        }
    }
}