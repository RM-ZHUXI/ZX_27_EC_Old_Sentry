/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_remote_DR16.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/7
  * @version        : v1.1
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

/**
  * @brief DJI DR16 遥控器设备层
  */

#ifndef DVC_REMOTE_H
#define DVC_REMOTE_H

#include "drv_usart.h"
#include "dma.h"

#define DR16_FRAME_LENGTH 18U

// 摇杆偏移与范围常量
#define DR16_CH_OFFSET (1024.0f)
#define DR16_CH_RANGE  (660.0f)

enum Enum_DR16_Switch_Status {
    DR16_Switch_Status_UP     = 1,
    DR16_Switch_Status_DOWN   = 2,
    DR16_Switch_Status_MIDDLE = 3,
};

enum Enum_DR16_Status {
    DR16_Status_DISABLE = 0,
    DR16_Status_ENABLE,
};

extern "C" void DR16_Dedicated_DMA1_Stream1_IRQHandler(void);
extern "C" void DR16_Dedicated_UART_ErrorCallback(UART_HandleTypeDef *huart);

class Class_DR16 {
public:
    // 获取归一化后的摇杆值 [-1.0, 1.0]
    inline float Get_Right_X() const { return Right_X; }
    inline float Get_Right_Y() const { return Right_Y; }
    inline float Get_Left_X() const  { return Left_X; }
    inline float Get_Left_Y() const  { return Left_Y; }

    inline Enum_DR16_Switch_Status Get_Left_Switch() const  { return Left_Switch; }
    inline Enum_DR16_Switch_Status Get_Right_Switch() const { return Right_Switch; }
    inline Enum_DR16_Status Get_Status() const { return Status; }

    inline int16_t Get_Raw_CH0() const { return Raw_CH0; }
    inline int16_t Get_Raw_CH1() const { return Raw_CH1; }
    inline int16_t Get_Raw_CH2() const { return Raw_CH2; }
    inline int16_t Get_Raw_CH3() const { return Raw_CH3; }
    inline uint8_t Get_Last_Rx_Length() const { return Last_Rx_Length; }
    inline uint32_t Get_Parse_Count() const { return Parse_Count; }
    inline uint32_t Get_Last_Update_Tick() const { return Last_Update_Tick; }
    inline uint32_t Get_UART_Rx_Event_Count() const { return UART_Rx_Event_Count; }
    inline uint32_t Get_UART_Error_Count() const { return UART_Error_Count; }
    inline uint8_t Get_UART_Last_Rx_Size() const { return static_cast<uint8_t>(UART_Last_Rx_Size); }
    inline uint8_t Get_DMA_Raw_Byte(uint16_t index) const { return (index < DR16_FRAME_LENGTH) ? Debug_Last_Raw_Frame[index] : 0U; }
    inline uint16_t Get_DMA_Raw_Size() const { return Debug_Last_Raw_Size; }
    inline uint32_t Get_DMA_Raw_Tick() const { return Debug_Last_Raw_Tick; }
    inline uint32_t Get_UART_Last_Error_Code() const { return UART_Last_Error_Code; }
    inline uint32_t Get_UART_Last_Status_Reg() const { return UART_Last_Status_Reg; }
    inline uint32_t Get_Valid_Frame_Count() const { return Valid_Frame_Count; }
    inline uint32_t Get_Invalid_Frame_Count() const { return Invalid_Frame_Count; }
    inline float Get_Wheel() const { return Wheel; }
    inline int16_t Get_Raw_Wheel() const { return Raw_Wheel; }
    inline UART_HandleTypeDef* Get_UART_Handle() const { return UART_Handle; }

    void Init(UART_HandleTypeDef *huart);
    void UART_RxCpltCallback(uint8_t *Buffer, uint16_t Length);
    void DMA_RxCpltCallback();
    void DMA_ErrorCallback(uint32_t error_code, uint32_t status_reg);
    void Check_Alive();
    void Restart_DMA();

private:
    UART_HandleTypeDef *UART_Handle = nullptr;
    Enum_DR16_Status Status = DR16_Status_DISABLE;

    // 逻辑数据
    float Right_X = 0, Right_Y = 0, Left_X = 0, Left_Y = 0;
    float Wheel = 0.0f;
    Enum_DR16_Switch_Status Left_Switch = DR16_Switch_Status_UP;
    Enum_DR16_Switch_Status Right_Switch = DR16_Switch_Status_UP;

    uint32_t Last_Update_Tick = 0;
    int16_t Raw_CH0 = 1024;
    int16_t Raw_CH1 = 1024;
    int16_t Raw_CH2 = 1024;
    int16_t Raw_CH3 = 1024;
    int16_t Raw_Wheel = 0;
    uint16_t Last_Rx_Length = 0;
    uint32_t Parse_Count = 0;
    uint32_t UART_Rx_Event_Count = 0;
    uint32_t UART_Error_Count = 0;
    uint16_t UART_Last_Rx_Size = 0;
    uint32_t UART_Last_Error_Code = 0;
    uint32_t UART_Last_Status_Reg = 0;
    uint32_t Valid_Frame_Count = 0;
    uint32_t Invalid_Frame_Count = 0;
    uint16_t Debug_Last_Raw_Size = 0;
    uint32_t Debug_Last_Raw_Tick = 0;
    uint8_t DMA_Buffer[DR16_FRAME_LENGTH] = {0};
    uint8_t Last_Frame[DR16_FRAME_LENGTH] = {0};
    uint8_t Debug_Last_Raw_Frame[DR16_FRAME_LENGTH] = {0};
};


#endif
