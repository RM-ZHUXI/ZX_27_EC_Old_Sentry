/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_Serial_Debug.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef SERIAL_DEBUG_H
#define SERIAL_DEBUG_H

#include "drv_usart.h"
#include "alg_PID.h"
#include <cstdio>
#include <cstdarg>
#include <cstring>

#define DEBUG_BUFFER_SIZE 512
#define MAX_DEBUG_PID_NUM 10

class Class_Serial_Debug {
public:
    // 初始化：传入底层串口句柄
    void Init(UART_HandleTypeDef *huart);

    // 波形绘制 (二进制协议)
    void Plot(int num, ...);

    // 日志打印
    void Printf(const char *format, ...);
    void Log_Debug(const char *format, ...);
    void Log_Info(const char *format, ...);
    void Log_Warn(const char *format, ...);
    void Log_Error(const char *format, ...);

    // PID 绑定
    void Bind_PID(uint8_t id, Class_PID *pid_obj);

    // 内部使用的接收回调函数 (需公有或通过友元调用)
    void UART_RxCpltCallback(uint8_t *Rx_Data, uint16_t Length);

private:
    Struct_UART_Manage_Object *UART_Obj = nullptr; // 指向底层驱动对象
    uint8_t Tx_Buffer[DEBUG_BUFFER_SIZE];          // 发送缓存
    Class_PID *Bound_PIDs[MAX_DEBUG_PID_NUM] = {nullptr};

    void Send_Raw(const uint8_t *data, uint16_t len);
    void Print_With_Label(const char *label, const char *format, va_list args);
    void Process_Hex_Command(uint8_t *data, uint16_t len);
};

extern Class_Serial_Debug Serial_Debug_Object;

#endif