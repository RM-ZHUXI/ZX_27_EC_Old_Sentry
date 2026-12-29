/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : drv_usart.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/6
  * @version        : v1.1
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef DRV_USART_H
#define DRV_USART_H

#include "usart.h"
#include "stm32f4xx_hal.h"

#define UART_DEVICE_MAX_NUM 6       // 最大串口数量
#define UART_BUFFER_SIZE 512        // 缓冲区深度
#define UART_SLOT_COUNT 2           // 双缓冲

typedef void (*UART_Call_Back)(uint8_t *Buffer, uint16_t Length);

struct Struct_UART_Manage_Object {
    UART_HandleTypeDef *huart;
    uint8_t Rx_Buffer[UART_SLOT_COUNT][UART_BUFFER_SIZE];
    uint8_t Rx_Slot_Index;
    uint16_t Max_Rx_Length;
    UART_Call_Back Callback_Function;
    uint32_t Rx_Event_Count;
    uint32_t Error_Count;
    uint16_t Last_Rx_Size;

    uint8_t Debug_Last_Raw_Frame[UART_BUFFER_SIZE];
    uint16_t Debug_Last_Raw_Size;
    uint32_t Debug_Last_Raw_Tick;
    uint32_t Debug_Last_Error_Code;
    uint32_t Debug_Last_Status_Reg;
};

// 核心接口
Struct_UART_Manage_Object* UART_Init(UART_HandleTypeDef *huart, UART_Call_Back Callback_Function, uint16_t Max_Rx_Length);
uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length);

#endif