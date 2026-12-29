/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_remote_VT13.cpp
  * @brief          : VT13/图传链路遥控模块实现，对齐 dm_hc02_test 的
  *                   dvc_image_transform 数据语义与接口风格。
  * @author         : CHAOS
  * @date           : 2026/4/16
  * @version        : v1.2
  ******************************************************************************
  */
/* USER CODE END Header */

#include "mod_Remote_VT13.h"
#include <cmath>

static Class_Remote_VT13 *VT13_Instance = nullptr;

static constexpr float VT13_ANALOG_FILTER_ALPHA = 0.28f;
static constexpr float VT13_ANALOG_FILTER_ALPHA_PITCH = 0.38f;
static constexpr float VT13_ANALOG_DEADBAND = 0.035f;
static constexpr float VT13_ANALOG_DEADBAND_PITCH = 0.050f;
static constexpr float VT13_ANALOG_CENTER_SNAP_RAW = 0.020f;
static constexpr float VT13_ANALOG_CENTER_SNAP_FILTER = 0.085f;

float Class_Remote_VT13::Clamp_Norm(float value)
{
    if (value > 1.0f) return 1.0f;
    if (value < -1.0f) return -1.0f;
    return value;
}

float Class_Remote_VT13::Apply_Analog_Deadband(float value, float deadband)
{
    if (value > deadband) return (value - deadband) / (1.0f - deadband);
    if (value < -deadband) return (value + deadband) / (1.0f - deadband);
    return 0.0f;
}

float Class_Remote_VT13::Lowpass(float prev, float input, float alpha)
{
    return prev + alpha * (input - prev);
}

uint32_t Class_Remote_VT13::Get_BitsLE(const uint8_t *buf, uint16_t offset, uint8_t len)
{
    uint16_t byte_idx = offset / 8U;
    uint8_t bit_idx = offset % 8U;

    uint32_t w = 0;
    w |= static_cast<uint32_t>(buf[byte_idx + 0U]) << 0U;
    w |= static_cast<uint32_t>(buf[byte_idx + 1U]) << 8U;
    w |= static_cast<uint32_t>(buf[byte_idx + 2U]) << 16U;
    w |= static_cast<uint32_t>(buf[byte_idx + 3U]) << 24U;

    w >>= bit_idx;
    if (len >= 32U)
    {
        return w;
    }
    return w & ((1UL << len) - 1UL);
}

void Class_Remote_VT13::Init(UART_HandleTypeDef *huart)
{
    VT13_Instance = this;
    UART_Obj = UART_Init(huart, [](uint8_t *buffer, uint16_t length)
    {
        if (VT13_Instance != nullptr)
        {
            VT13_Instance->UART_RxCpltCallback(buffer, length);
        }
    }, 64U);

    Alive_Flag = 0;
    Alive_Flag_Pre = 0;
    Status = VT13_Status_DISABLE;
    Parse_Len = 0;
    std::memset(Parse_Buffer, 0, sizeof(Parse_Buffer));
    std::memset(&Raw, 0, sizeof(Raw));
    std::memset(&Pre_Raw, 0, sizeof(Pre_Raw));
    Data = {};
    Filtered_Right_X = 0.0f;
    Filtered_Right_Y = 0.0f;
    Filtered_Left_X = 0.0f;
    Filtered_Left_Y = 0.0f;
    Filtered_Dial = 0.0f;
    Raw_Right_X_Norm = 0.0f;
    Raw_Right_Y_Norm = 0.0f;
    Raw_Left_X_Norm = 0.0f;
    Raw_Left_Y_Norm = 0.0f;
    Raw_Dial_Norm = 0.0f;
}

void Class_Remote_VT13::UART_RxCpltCallback(uint8_t *buffer, uint16_t length)
{
    if (Data_Process(buffer, length))
    {
        Alive_Flag++;
    }
}

void Class_Remote_VT13::TIM_100ms_Alive_PeriodElapsedCallback()
{
    if (Alive_Flag == Alive_Flag_Pre)
    {
        Status = VT13_Status_DISABLE;
    }
    else
    {
        Status = VT13_Status_ENABLE;
    }
    Alive_Flag_Pre = Alive_Flag;
}

void Class_Remote_VT13::TIM_1ms_Calculate_PeriodElapsedCallback()
{
    Judge_ModeSwitch(&Data.Mode_Switch, static_cast<uint8_t>(Raw.Mode_SW), static_cast<uint8_t>(Pre_Raw.Mode_SW));

    Judge_Key(&Data.Pause, static_cast<uint8_t>(Raw.Pause), static_cast<uint8_t>(Pre_Raw.Pause));
    Judge_Key(&Data.Custom_Left, static_cast<uint8_t>(Raw.Switch_1), static_cast<uint8_t>(Pre_Raw.Switch_1));
    Judge_Key(&Data.Custom_Right, static_cast<uint8_t>(Raw.Switch_2), static_cast<uint8_t>(Pre_Raw.Switch_2));
    Judge_Key(&Data.Trigger, static_cast<uint8_t>(Raw.Trig), static_cast<uint8_t>(Pre_Raw.Trig));

    Judge_Key(&Data.Mouse_Left_Key, Raw.Mouse_Left_Key ? 1U : 0U, Pre_Raw.Mouse_Left_Key ? 1U : 0U);
    Judge_Key(&Data.Mouse_Right_Key, Raw.Mouse_Right_Key ? 1U : 0U, Pre_Raw.Mouse_Right_Key ? 1U : 0U);
    Judge_Key(&Data.Mouse_Middle_Key, Raw.Mouse_Middle_Key ? 1U : 0U, Pre_Raw.Mouse_Middle_Key ? 1U : 0U);

    for (int i = 0; i < 16; ++i)
    {
        const uint8_t now = (Raw.Keyboard_Key >> i) & 0x1U;
        const uint8_t pre = (Pre_Raw.Keyboard_Key >> i) & 0x1U;
        Judge_Key(&Data.Keyboard_Key[i], now, pre);
    }

    Pre_Raw = Raw;
}

void Class_Remote_VT13::Judge_ModeSwitch(Enum_VT13_Switch_Status *sw, uint8_t now, uint8_t pre)
{
    if (now == VT13_Mode_Switch_C)
    {
        *sw = (pre == VT13_Mode_Switch_N) ? VT13_Switch_Status_TRIG_N_C : VT13_Switch_Status_C;
    }
    else if (now == VT13_Mode_Switch_N)
    {
        if (pre == VT13_Mode_Switch_C)
        {
            *sw = VT13_Switch_Status_TRIG_C_N;
        }
        else if (pre == VT13_Mode_Switch_S)
        {
            *sw = VT13_Switch_Status_TRIG_S_N;
        }
        else
        {
            *sw = VT13_Switch_Status_N;
        }
    }
    else
    {
        *sw = (pre == VT13_Mode_Switch_N) ? VT13_Switch_Status_TRIG_N_S : VT13_Switch_Status_S;
    }
}

void Class_Remote_VT13::Judge_Key(Enum_VT13_Key_Status *key, uint8_t now, uint8_t pre)
{
    if (now == 0U)
    {
        *key = (pre == 0U) ? VT13_Key_Status_FREE : VT13_Key_Status_TRIG_PRESSED_FREE;
    }
    else
    {
        *key = (pre == 0U) ? VT13_Key_Status_TRIG_FREE_PRESSED : VT13_Key_Status_PRESSED;
    }
}

bool Class_Remote_VT13::Data_Process(uint8_t *rx_data, uint16_t length)
{
    if (rx_data == nullptr || length == 0U)
    {
        return false;
    }

    bool parsed_ok = false;

    if ((Parse_Len + length) > sizeof(Parse_Buffer))
    {
        Parse_Len = 0U;
    }

    std::memcpy(&Parse_Buffer[Parse_Len], rx_data, length);
    Parse_Len = static_cast<uint16_t>(Parse_Len + length);

    while (Parse_Len >= VT13_FRAME_LENGTH)
    {
        int header_idx = -1;
        for (uint16_t i = 0; (i + 1U) < Parse_Len; ++i)
        {
            if (Parse_Buffer[i] == VT13_HEADER_1 && Parse_Buffer[i + 1U] == VT13_HEADER_2)
            {
                header_idx = static_cast<int>(i);
                break;
            }
        }

        if (header_idx < 0)
        {
            Parse_Len = 0U;
            break;
        }

        if (header_idx > 0)
        {
            std::memmove(Parse_Buffer, &Parse_Buffer[header_idx], Parse_Len - static_cast<uint16_t>(header_idx));
            Parse_Len = static_cast<uint16_t>(Parse_Len - static_cast<uint16_t>(header_idx));
        }

        if (Parse_Len < VT13_FRAME_LENGTH)
        {
            break;
        }

        if (!CRCUtility::VerifyCRC16(Parse_Buffer, VT13_FRAME_LENGTH))
        {
            std::memmove(Parse_Buffer, &Parse_Buffer[1], Parse_Len - 1U);
            Parse_Len = static_cast<uint16_t>(Parse_Len - 1U);
            continue;
        }

        Raw.Channel_0 = static_cast<uint16_t>(Get_BitsLE(Parse_Buffer, 16U, 11U));
        Raw.Channel_1 = static_cast<uint16_t>(Get_BitsLE(Parse_Buffer, 27U, 11U));
        Raw.Channel_2 = static_cast<uint16_t>(Get_BitsLE(Parse_Buffer, 38U, 11U));
        Raw.Channel_3 = static_cast<uint16_t>(Get_BitsLE(Parse_Buffer, 49U, 11U));
        Raw.Mode_SW = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 60U, 2U));
        Raw.Pause = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 62U, 1U));
        Raw.Switch_1 = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 63U, 1U));
        Raw.Switch_2 = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 64U, 1U));
        Raw.Dial = static_cast<uint16_t>(Get_BitsLE(Parse_Buffer, 65U, 11U));
        Raw.Trig = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 76U, 1U));

        Raw.Mouse_X = static_cast<int16_t>(Parse_Buffer[10] | (Parse_Buffer[11] << 8));
        Raw.Mouse_Y = static_cast<int16_t>(Parse_Buffer[12] | (Parse_Buffer[13] << 8));
        Raw.Mouse_Z = static_cast<int16_t>(Parse_Buffer[14] | (Parse_Buffer[15] << 8));
        Raw.Mouse_Left_Key = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 128U, 2U));
        Raw.Mouse_Right_Key = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 130U, 2U));
        Raw.Mouse_Middle_Key = static_cast<uint8_t>(Get_BitsLE(Parse_Buffer, 132U, 2U));
        Raw.Keyboard_Key = static_cast<uint16_t>(Get_BitsLE(Parse_Buffer, 136U, 16U));

        Raw_Right_X_Norm = Clamp_Norm((static_cast<float>(Raw.Channel_0) - VT13_ROCKER_OFFSET) / VT13_ROCKER_RANGE);
        Raw_Right_Y_Norm = Clamp_Norm((static_cast<float>(Raw.Channel_1) - VT13_ROCKER_OFFSET) / VT13_ROCKER_RANGE);
        Raw_Left_X_Norm = Clamp_Norm((static_cast<float>(Raw.Channel_2) - VT13_ROCKER_OFFSET) / VT13_ROCKER_RANGE);
        Raw_Left_Y_Norm = Clamp_Norm((static_cast<float>(Raw.Channel_3) - VT13_ROCKER_OFFSET) / VT13_ROCKER_RANGE);
        Raw_Dial_Norm = Clamp_Norm((static_cast<float>(Raw.Dial) - VT13_ROCKER_OFFSET) / VT13_ROCKER_RANGE);

        Filtered_Right_X = Lowpass(Filtered_Right_X, Raw_Right_X_Norm, VT13_ANALOG_FILTER_ALPHA);
        Filtered_Right_Y = Lowpass(Filtered_Right_Y, Raw_Right_Y_Norm, VT13_ANALOG_FILTER_ALPHA_PITCH);
        Filtered_Left_X = Lowpass(Filtered_Left_X, Raw_Left_X_Norm, VT13_ANALOG_FILTER_ALPHA);
        Filtered_Left_Y = Lowpass(Filtered_Left_Y, Raw_Left_Y_Norm, VT13_ANALOG_FILTER_ALPHA);
        Filtered_Dial = Lowpass(Filtered_Dial, Raw_Dial_Norm, VT13_ANALOG_FILTER_ALPHA);

        /*
         * 俯仰摇杆中位快速归零：
         * 1) 原始值已回中位时，优先把滤波尾巴快速压掉；
         * 2) 避免松杆后仍残留一截假的俯仰输入，影响目标角贴合与稳定性。
         */
        if (std::fabs(Raw_Right_Y_Norm) <= VT13_ANALOG_CENTER_SNAP_RAW)
        {
            if (std::fabs(Filtered_Right_Y) <= VT13_ANALOG_CENTER_SNAP_FILTER)
            {
                Filtered_Right_Y = 0.0f;
            }
            else
            {
                Filtered_Right_Y *= 0.45f;
            }
        }

        Data.Right_X = Apply_Analog_Deadband(Filtered_Right_X, VT13_ANALOG_DEADBAND);
        Data.Right_Y = Apply_Analog_Deadband(Filtered_Right_Y, VT13_ANALOG_DEADBAND_PITCH);
        Data.Left_X = Apply_Analog_Deadband(Filtered_Left_X, VT13_ANALOG_DEADBAND);
        Data.Left_Y = Apply_Analog_Deadband(Filtered_Left_Y, VT13_ANALOG_DEADBAND);
        Data.Dial = Apply_Analog_Deadband(Filtered_Dial, VT13_ANALOG_DEADBAND);
        Data.Mouse_X = static_cast<float>(Raw.Mouse_X) / 32768.0f;
        Data.Mouse_Y = static_cast<float>(Raw.Mouse_Y) / 32768.0f;
        Data.Mouse_Z = static_cast<float>(Raw.Mouse_Z) / 32768.0f;

        Status = VT13_Status_ENABLE;
        parsed_ok = true;

        std::memmove(Parse_Buffer, &Parse_Buffer[VT13_FRAME_LENGTH], Parse_Len - VT13_FRAME_LENGTH);
        Parse_Len = static_cast<uint16_t>(Parse_Len - VT13_FRAME_LENGTH);
    }

    return parsed_ok;
}
