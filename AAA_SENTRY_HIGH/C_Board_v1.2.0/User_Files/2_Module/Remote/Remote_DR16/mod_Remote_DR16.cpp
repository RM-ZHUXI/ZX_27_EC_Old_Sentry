/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_remote_DR16.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/7
  * @version        : v1.1
  ******************************************************************************
  * @attention      : DR16 RX path uses dedicated USART3 + DMA fixed 18-byte
  *                   receiver, matching the old project style as closely as
  *                   possible while staying in the current HAL framework.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "mod_Remote_DR16.h"
#include <cstring>

static Class_DR16* DR16_Instance = nullptr;

static bool DR16_FrameLooksValid(const uint8_t *buf)
{
    if (buf == nullptr)
    {
        return false;
    }

    const int16_t ch0 = static_cast<int16_t>(((static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8)) & 0x07FF));
    const int16_t ch1 = static_cast<int16_t>((((static_cast<uint16_t>(buf[1]) >> 3) | (static_cast<uint16_t>(buf[2]) << 5)) & 0x07FF));
    const int16_t ch2 = static_cast<int16_t>((((static_cast<uint16_t>(buf[2]) >> 6) | (static_cast<uint16_t>(buf[3]) << 2) | (static_cast<uint16_t>(buf[4]) << 10)) & 0x07FF));
    const int16_t ch3 = static_cast<int16_t>((((static_cast<uint16_t>(buf[4]) >> 1) | (static_cast<uint16_t>(buf[5]) << 7)) & 0x07FF));

    const Enum_DR16_Switch_Status left_switch  = static_cast<Enum_DR16_Switch_Status>(((buf[5] >> 4) & 0x0C) >> 2);
    const Enum_DR16_Switch_Status right_switch = static_cast<Enum_DR16_Switch_Status>((buf[5] >> 4) & 0x03);

    const bool switch_valid = (left_switch >= DR16_Switch_Status_UP && left_switch <= DR16_Switch_Status_MIDDLE) &&
                              (right_switch >= DR16_Switch_Status_UP && right_switch <= DR16_Switch_Status_MIDDLE);
    const bool channel_valid = (ch0 >= 364 && ch0 <= 1684) &&
                               (ch1 >= 364 && ch1 <= 1684) &&
                               (ch2 >= 364 && ch2 <= 1684) &&
                               (ch3 >= 364 && ch3 <= 1684);

    return switch_valid && channel_valid;
}

void Class_DR16::Init(UART_HandleTypeDef *huart)
{
    DR16_Instance = this;
    UART_Handle = huart;
    Status = DR16_Status_DISABLE;
    Right_X = Right_Y = Left_X = Left_Y = 0.0f;
    Left_Switch = DR16_Switch_Status_UP;
    Right_Switch = DR16_Switch_Status_UP;
    Raw_CH0 = Raw_CH1 = Raw_CH2 = Raw_CH3 = static_cast<int16_t>(DR16_CH_OFFSET);
    Raw_Wheel = 0;
    Wheel = 0.0f;
    Last_Update_Tick = 0;
    Last_Rx_Length = 0;
    Parse_Count = 0;
    UART_Rx_Event_Count = 0;
    UART_Error_Count = 0;
    UART_Last_Rx_Size = 0;
    UART_Last_Error_Code = 0;
    UART_Last_Status_Reg = 0;
    Valid_Frame_Count = 0;
    Invalid_Frame_Count = 0;
    Debug_Last_Raw_Size = 0;
    Debug_Last_Raw_Tick = 0;
    std::memset(DMA_Buffer, 0, sizeof(DMA_Buffer));
    std::memset(Last_Frame, 0, sizeof(Last_Frame));
    std::memset(Debug_Last_Raw_Frame, 0, sizeof(Debug_Last_Raw_Frame));

    if (UART_Handle == nullptr)
    {
        return;
    }

    HAL_UART_DMAStop(UART_Handle);
    __HAL_UART_CLEAR_PEFLAG(UART_Handle);

    if (HAL_UART_Receive_DMA(UART_Handle, DMA_Buffer, DR16_FRAME_LENGTH) != HAL_OK)
    {
        UART_Error_Count++;
        UART_Last_Error_Code = UART_Handle->ErrorCode;
        UART_Last_Status_Reg = UART_Handle->Instance->SR;
        return;
    }

    if (UART_Handle->hdmarx != nullptr)
    {
        __HAL_DMA_DISABLE_IT(UART_Handle->hdmarx, DMA_IT_HT);
    }
}

void Class_DR16::DMA_RxCpltCallback()
{
    Debug_Last_Raw_Size = DR16_FRAME_LENGTH;
    Debug_Last_Raw_Tick = HAL_GetTick();
    UART_Last_Rx_Size = DR16_FRAME_LENGTH;
    std::memcpy(Debug_Last_Raw_Frame, DMA_Buffer, DR16_FRAME_LENGTH);

    UART_Rx_Event_Count++;

    if (DR16_FrameLooksValid(DMA_Buffer))
    {
        UART_RxCpltCallback(DMA_Buffer, DR16_FRAME_LENGTH);
    }
    else
    {
        Last_Rx_Length = DR16_FRAME_LENGTH;
        Invalid_Frame_Count++;
    }

    /* USART3 RX DMA is configured as circular mode in this project.
       After clearing the TC flag in the IRQ handler, the next 18-byte frame
       will be received automatically, so no manual restart is needed here. */
}

void Class_DR16::DMA_ErrorCallback(uint32_t error_code, uint32_t status_reg)
{
    UART_Error_Count++;
    UART_Last_Error_Code = error_code;

    UART_Last_Status_Reg = status_reg;
    Restart_DMA();
}

void Class_DR16::UART_RxCpltCallback(uint8_t *Buffer, uint16_t Length)
{
    Last_Rx_Length = Length;
    if (Buffer == nullptr || Length != DR16_FRAME_LENGTH)
    {
        Invalid_Frame_Count++;
        return;
    }

    std::memcpy(this->Last_Frame, Buffer, DR16_FRAME_LENGTH);

    Raw_CH0 = static_cast<int16_t>(((static_cast<uint16_t>(Buffer[0]) | (static_cast<uint16_t>(Buffer[1]) << 8)) & 0x07FF));
    Raw_CH1 = static_cast<int16_t>((((static_cast<uint16_t>(Buffer[1]) >> 3) | (static_cast<uint16_t>(Buffer[2]) << 5)) & 0x07FF));
    Raw_CH2 = static_cast<int16_t>((((static_cast<uint16_t>(Buffer[2]) >> 6) | (static_cast<uint16_t>(Buffer[3]) << 2) | (static_cast<uint16_t>(Buffer[4]) << 10)) & 0x07FF));
    Raw_CH3 = static_cast<int16_t>((((static_cast<uint16_t>(Buffer[4]) >> 1) | (static_cast<uint16_t>(Buffer[5]) << 7)) & 0x07FF));

    Left_Switch  = static_cast<Enum_DR16_Switch_Status>(((Buffer[5] >> 4) & 0x0C) >> 2);
    Right_Switch = static_cast<Enum_DR16_Switch_Status>((Buffer[5] >> 4) & 0x03);
    Raw_Wheel = -static_cast<int16_t>(((static_cast<uint16_t>(Buffer[16]) | (static_cast<uint16_t>(Buffer[17]) << 8)) & 0x07FF) - 1024);

    const bool switch_valid = (Left_Switch >= DR16_Switch_Status_UP && Left_Switch <= DR16_Switch_Status_MIDDLE) &&
                              (Right_Switch >= DR16_Switch_Status_UP && Right_Switch <= DR16_Switch_Status_MIDDLE);
    const bool channel_valid = (Raw_CH0 >= 364 && Raw_CH0 <= 1684) &&
                               (Raw_CH1 >= 364 && Raw_CH1 <= 1684) &&
                               (Raw_CH2 >= 364 && Raw_CH2 <= 1684) &&
                               (Raw_CH3 >= 364 && Raw_CH3 <= 1684);

    if (!(switch_valid && channel_valid))
    {
        Invalid_Frame_Count++;
        return;
    }

    Last_Update_Tick = HAL_GetTick();
    Status = DR16_Status_ENABLE;
    Parse_Count++;
    Valid_Frame_Count++;

    Right_X = (Raw_CH0 - DR16_CH_OFFSET) / DR16_CH_RANGE;
    Right_Y = (Raw_CH1 - DR16_CH_OFFSET) / DR16_CH_RANGE;
    Left_X  = (Raw_CH2 - DR16_CH_OFFSET) / DR16_CH_RANGE;
    Left_Y  = (Raw_CH3 - DR16_CH_OFFSET) / DR16_CH_RANGE;
    Wheel   = static_cast<float>(Raw_Wheel) / DR16_CH_RANGE;
    if (Wheel > 1.0f) Wheel = 1.0f;
    if (Wheel < -1.0f) Wheel = -1.0f;
}

void Class_DR16::Check_Alive()
{
    if (HAL_GetTick() - Last_Update_Tick > 100)
    {
        Status = DR16_Status_DISABLE;
        Right_X = Right_Y = Left_X = Left_Y = 0.0f;
        Wheel = 0.0f;
    }
}

void Class_DR16::Restart_DMA()
{
    if (UART_Handle == nullptr || UART_Handle->hdmarx == nullptr)
    {
        return;
    }

    DMA_HandleTypeDef *hdma = UART_Handle->hdmarx;

    HAL_UART_DMAStop(UART_Handle);
    __HAL_UART_CLEAR_PEFLAG(UART_Handle);
    std::memset(DMA_Buffer, 0, sizeof(DMA_Buffer));

    if (HAL_UART_Receive_DMA(UART_Handle, DMA_Buffer, DR16_FRAME_LENGTH) != HAL_OK)
    {
        UART_Error_Count++;
        UART_Last_Error_Code = UART_Handle->ErrorCode;
        UART_Last_Status_Reg = UART_Handle->Instance->SR;
        return;
    }

    __HAL_DMA_DISABLE_IT(hdma, DMA_IT_HT);
}

extern "C" void DR16_Dedicated_DMA1_Stream1_IRQHandler(void)
{
    if (DR16_Instance == nullptr || DR16_Instance->Get_UART_Handle() == nullptr)
    {
        return;
    }

    DMA_HandleTypeDef *hdma = DR16_Instance->Get_UART_Handle()->hdmarx;
    if (hdma == nullptr)
    {
        return;
    }

    const bool tc = (__HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma)) != RESET) &&
                    (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_TC) != RESET);
    const bool te = (__HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_TE_FLAG_INDEX(hdma)) != RESET) &&
                    (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_TE) != RESET);
    const bool dme = (__HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_DME_FLAG_INDEX(hdma)) != RESET) &&
                     (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_DME) != RESET);
    const bool fe = (__HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_FE_FLAG_INDEX(hdma)) != RESET) &&
                    (__HAL_DMA_GET_IT_SOURCE(hdma, DMA_IT_FE) != RESET);

    if (te || dme || fe)
    {
        uint32_t err = 0;
        if (te) err |= HAL_DMA_ERROR_TE;
        if (dme) err |= HAL_DMA_ERROR_DME;
        if (fe) err |= HAL_DMA_ERROR_FE;

        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_HT_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TE_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_DME_FLAG_INDEX(hdma));
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_FE_FLAG_INDEX(hdma));
        DR16_Instance->DMA_ErrorCallback(err, DR16_Instance->Get_UART_Handle()->Instance->SR);
        return;
    }

    if (tc)
    {
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
        DR16_Instance->DMA_RxCpltCallback();
    }
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (DR16_Instance != nullptr && huart == DR16_Instance->Get_UART_Handle())
    {
        DR16_Instance->DMA_RxCpltCallback();
    }
}

extern "C" void DR16_Dedicated_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (DR16_Instance != nullptr && huart == DR16_Instance->Get_UART_Handle())
    {
        DR16_Instance->DMA_ErrorCallback(huart->ErrorCode, huart->Instance->SR);
    }
}
