/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : drv_usart.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/6
  * @version        : v1.1
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "drv_usart.h"

extern "C" void DR16_Dedicated_UART_ErrorCallback(UART_HandleTypeDef *huart);

// 静态内存池，避免动态分配产生碎片
static Struct_UART_Manage_Object UART_Pool[UART_DEVICE_MAX_NUM];
static Struct_UART_Manage_Object* UART_Manage_Objects[UART_DEVICE_MAX_NUM];
static uint8_t Registered_Count = 0;

extern bool init_finished;

Struct_UART_Manage_Object* UART_Init(UART_HandleTypeDef *huart, UART_Call_Back Callback_Function, uint16_t Max_Rx_Length) {
    if (huart == nullptr || Registered_Count >= UART_DEVICE_MAX_NUM) return nullptr;

    Struct_UART_Manage_Object* obj = &UART_Pool[Registered_Count];
    obj->huart = huart;
    obj->Callback_Function = Callback_Function;
    obj->Max_Rx_Length = (Max_Rx_Length > UART_BUFFER_SIZE) ? UART_BUFFER_SIZE : Max_Rx_Length;
    obj->Rx_Slot_Index = 0;
    obj->Rx_Event_Count = 0;
    obj->Error_Count = 0;
    obj->Last_Rx_Size = 0;
    obj->Debug_Last_Raw_Size = 0;
    obj->Debug_Last_Raw_Tick = 0;
    obj->Debug_Last_Error_Code = 0;
    obj->Debug_Last_Status_Reg = 0;
    for (uint16_t i = 0; i < UART_BUFFER_SIZE; i++) {
        obj->Debug_Last_Raw_Frame[i] = 0;
    }

    UART_Manage_Objects[Registered_Count++] = obj;

    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, obj->Rx_Buffer[obj->Rx_Slot_Index], obj->Max_Rx_Length) != HAL_OK) {
        obj->Error_Count++;
    }
    return obj;
}

static void UART_Dispatch_Service(Struct_UART_Manage_Object* obj, uint16_t Size) {
    uint8_t* last_rx_data_ptr = obj->Rx_Buffer[obj->Rx_Slot_Index];
    obj->Rx_Event_Count++;
    obj->Last_Rx_Size = Size;
    obj->Debug_Last_Raw_Size = Size;
    obj->Debug_Last_Raw_Tick = HAL_GetTick();
    obj->Debug_Last_Status_Reg = obj->huart->Instance->SR;

    for (uint16_t i = 0; i < UART_BUFFER_SIZE; i++) {
        obj->Debug_Last_Raw_Frame[i] = 0;
    }
    uint16_t copy_len = (Size > UART_BUFFER_SIZE) ? UART_BUFFER_SIZE : Size;
    for (uint16_t i = 0; i < copy_len; i++) {
        obj->Debug_Last_Raw_Frame[i] = last_rx_data_ptr[i];
    }

    obj->Rx_Slot_Index = (obj->Rx_Slot_Index + 1) % UART_SLOT_COUNT;

    // 立即重启DMA，指向新槽位
    if (HAL_UARTEx_ReceiveToIdle_DMA(obj->huart, obj->Rx_Buffer[obj->Rx_Slot_Index], obj->Max_Rx_Length) != HAL_OK) {
        obj->Error_Count++;
    }

    if (obj->Callback_Function != nullptr) {
        obj->Callback_Function(last_rx_data_ptr, Size);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    for (int i = 0; i < Registered_Count; i++) {
        if (UART_Manage_Objects[i]->huart->Instance == huart->Instance) {
            /*
             * 启动阶段同样必须立即重挂 DMA。
             *
             * 否则一旦 USART 在 init_finished 置位前先收到 1 帧数据，
             * 这里直接 return 会导致 ReceiveToIdle DMA 不再重启，后续
             * VT13/图传链路就会表现为“永久离线”。
             *
             * 处理原则：
             * 1. 初始化未完成时，不上交给上层协议解析；
             * 2. 但底层 DMA 接收一定要继续挂着，保证后续帧还能进来。
             */
            if (!init_finished) {
                Struct_UART_Manage_Object* obj = UART_Manage_Objects[i];
                obj->Rx_Event_Count++;
                obj->Last_Rx_Size = Size;
                obj->Debug_Last_Raw_Size = Size;
                obj->Debug_Last_Raw_Tick = HAL_GetTick();
                obj->Debug_Last_Status_Reg = obj->huart->Instance->SR;

                for (uint16_t j = 0; j < UART_BUFFER_SIZE; j++) {
                    obj->Debug_Last_Raw_Frame[j] = 0;
                }
                uint8_t* last_rx_data_ptr = obj->Rx_Buffer[obj->Rx_Slot_Index];
                uint16_t copy_len = (Size > UART_BUFFER_SIZE) ? UART_BUFFER_SIZE : Size;
                for (uint16_t j = 0; j < copy_len; j++) {
                    obj->Debug_Last_Raw_Frame[j] = last_rx_data_ptr[j];
                }

                obj->Rx_Slot_Index = (obj->Rx_Slot_Index + 1) % UART_SLOT_COUNT;
                if (HAL_UARTEx_ReceiveToIdle_DMA(obj->huart,
                                                 obj->Rx_Buffer[obj->Rx_Slot_Index],
                                                 obj->Max_Rx_Length) != HAL_OK) {
                    obj->Error_Count++;
                }
                return;
            }

            UART_Dispatch_Service(UART_Manage_Objects[i], Size);
            return;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart != nullptr && huart->Instance == USART3) {
        DR16_Dedicated_UART_ErrorCallback(huart);
        return;
    }
    for (int i = 0; i < Registered_Count; i++) {
        if (UART_Manage_Objects[i]->huart->Instance == huart->Instance) {
            UART_Manage_Objects[i]->Error_Count++;
            UART_Manage_Objects[i]->Debug_Last_Error_Code = huart->ErrorCode;
            UART_Manage_Objects[i]->Debug_Last_Status_Reg = huart->Instance->SR;
            if (HAL_UARTEx_ReceiveToIdle_DMA(huart,
                UART_Manage_Objects[i]->Rx_Buffer[UART_Manage_Objects[i]->Rx_Slot_Index],
                UART_Manage_Objects[i]->Max_Rx_Length) != HAL_OK) {
                UART_Manage_Objects[i]->Error_Count++;
                UART_Manage_Objects[i]->Debug_Last_Error_Code = huart->ErrorCode;
                UART_Manage_Objects[i]->Debug_Last_Status_Reg = huart->Instance->SR;
            }
            return;
        }
    }
}

uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length) {
    return HAL_UART_Transmit_DMA(huart, Data, Length);
}