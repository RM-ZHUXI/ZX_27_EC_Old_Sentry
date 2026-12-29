/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_remote_VT13.h
  * @brief          : VT13/图传链路遥控模块，对齐 dm_hc02_test 的
  *                   dvc_image_transform 接口风格。
  * @author         : CHAOS
  * @date           : 2026/4/16
  * @version        : v1.2
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef MOD_REMOTE_VT13_H
#define MOD_REMOTE_VT13_H

#include "drv_usart.h"
#include "alg_crc.h"
#include <cstdint>
#include <cstring>

#define VT13_FRAME_LENGTH      (21U)
#define VT13_HEADER_1          (0xA9U)
#define VT13_HEADER_2          (0x53U)
#define VT13_ROCKER_OFFSET     (1024.0f)
#define VT13_ROCKER_RANGE      (660.0f)

#define VT13_Mode_Switch_C     ((uint8_t)0)
#define VT13_Mode_Switch_N     ((uint8_t)1)
#define VT13_Mode_Switch_S     ((uint8_t)2)

#define VT13_Button_Released   ((uint8_t)0)
#define VT13_Button_Pressed    ((uint8_t)1)

#define VT13_KEY_W             0
#define VT13_KEY_S             1
#define VT13_KEY_A             2
#define VT13_KEY_D             3
#define VT13_KEY_SHIFT         4
#define VT13_KEY_CTRL          5
#define VT13_KEY_Q             6
#define VT13_KEY_E             7
#define VT13_KEY_R             8
#define VT13_KEY_F             9
#define VT13_KEY_G             10
#define VT13_KEY_Z             11
#define VT13_KEY_X             12
#define VT13_KEY_C             13
#define VT13_KEY_V             14
#define VT13_KEY_B             15

enum Enum_VT13_Status
{
    VT13_Status_ENABLE = 0,
    VT13_Status_DISABLE
};

enum Enum_VT13_Switch_Status
{
    VT13_Switch_Status_C = 0,
    VT13_Switch_Status_TRIG_C_N,
    VT13_Switch_Status_TRIG_N_C,
    VT13_Switch_Status_N,
    VT13_Switch_Status_TRIG_N_S,
    VT13_Switch_Status_TRIG_S_N,
    VT13_Switch_Status_S,
};

enum Enum_VT13_Key_Status
{
    VT13_Key_Status_FREE = 0,
    VT13_Key_Status_TRIG_FREE_PRESSED,
    VT13_Key_Status_TRIG_PRESSED_FREE,
    VT13_Key_Status_PRESSED,
};

/* 兼容旧版 C_Board 代码命名 */
#define VT13_Trigger_Up        VT13_Button_Released
#define VT13_Trigger_Down      VT13_Button_Pressed

typedef Enum_VT13_Status Enum_Image_Transform_Status;
typedef Enum_VT13_Switch_Status Enum_Image_Transform_Switch_Status;
typedef Enum_VT13_Key_Status Enum_Image_Transform_Key_Status;

#define Image_Transform_FRAME_LEN               VT13_FRAME_LENGTH
#define Image_Transform_HEADER_1                VT13_HEADER_1
#define Image_Transform_HEADER_2                VT13_HEADER_2
#define Image_Transform_Mode_SW_C               VT13_Mode_Switch_C
#define Image_Transform_Mode_SW_N               VT13_Mode_Switch_N
#define Image_Transform_Mode_SW_S               VT13_Mode_Switch_S
#define Image_Transform_BTN_RELEASED            VT13_Button_Released
#define Image_Transform_BTN_PRESSED             VT13_Button_Pressed
#define Image_Transform_KEY_W                   VT13_KEY_W
#define Image_Transform_KEY_S                   VT13_KEY_S
#define Image_Transform_KEY_A                   VT13_KEY_A
#define Image_Transform_KEY_D                   VT13_KEY_D
#define Image_Transform_KEY_SHIFT               VT13_KEY_SHIFT
#define Image_Transform_KEY_CTRL                VT13_KEY_CTRL
#define Image_Transform_KEY_Q                   VT13_KEY_Q
#define Image_Transform_KEY_E                   VT13_KEY_E
#define Image_Transform_KEY_R                   VT13_KEY_R
#define Image_Transform_KEY_F                   VT13_KEY_F
#define Image_Transform_KEY_G                   VT13_KEY_G
#define Image_Transform_KEY_Z                   VT13_KEY_Z
#define Image_Transform_KEY_X                   VT13_KEY_X
#define Image_Transform_KEY_C                   VT13_KEY_C
#define Image_Transform_KEY_V                   VT13_KEY_V
#define Image_Transform_KEY_B                   VT13_KEY_B
#define Image_Transform_Status_ENABLE           VT13_Status_ENABLE
#define Image_Transform_Status_DISABLE          VT13_Status_DISABLE
#define Image_Transform_Switch_Status_C         VT13_Switch_Status_C
#define Image_Transform_Switch_Status_TRIG_C_N  VT13_Switch_Status_TRIG_C_N
#define Image_Transform_Switch_Status_TRIG_N_C  VT13_Switch_Status_TRIG_N_C
#define Image_Transform_Switch_Status_N         VT13_Switch_Status_N
#define Image_Transform_Switch_Status_TRIG_N_S  VT13_Switch_Status_TRIG_N_S
#define Image_Transform_Switch_Status_TRIG_S_N  VT13_Switch_Status_TRIG_S_N
#define Image_Transform_Switch_Status_S         VT13_Switch_Status_S
#define Image_Transform_Key_Status_FREE         VT13_Key_Status_FREE
#define Image_Transform_Key_Status_TRIG_FREE_PRESSED VT13_Key_Status_TRIG_FREE_PRESSED
#define Image_Transform_Key_Status_TRIG_PRESSED_FREE VT13_Key_Status_TRIG_PRESSED_FREE
#define Image_Transform_Key_Status_PRESSED      VT13_Key_Status_PRESSED

struct Struct_VT13_UART_Data
{
    uint64_t Channel_0 : 11;
    uint64_t Channel_1 : 11;
    uint64_t Channel_2 : 11;
    uint64_t Channel_3 : 11;
    uint64_t Mode_SW : 2;
    uint64_t Pause : 1;
    uint64_t Switch_1 : 1;
    uint64_t Switch_2 : 1;
    uint64_t Dial : 11;
    uint64_t Trig : 1;
    int16_t Mouse_X;
    int16_t Mouse_Y;
    int16_t Mouse_Z;
    uint8_t Mouse_Left_Key;
    uint8_t Mouse_Right_Key;
    uint8_t Mouse_Middle_Key;
    uint16_t Keyboard_Key;
};

struct Struct_VT13_Data
{
    float Right_X = 0.0f;
    float Right_Y = 0.0f;
    float Left_X = 0.0f;
    float Left_Y = 0.0f;
    Enum_VT13_Switch_Status Mode_Switch = VT13_Switch_Status_C;
    Enum_VT13_Key_Status Pause = VT13_Key_Status_FREE;
    Enum_VT13_Key_Status Custom_Left = VT13_Key_Status_FREE;
    Enum_VT13_Key_Status Custom_Right = VT13_Key_Status_FREE;
    Enum_VT13_Key_Status Trigger = VT13_Key_Status_FREE;
    float Dial = 0.0f;
    float Mouse_X = 0.0f;
    float Mouse_Y = 0.0f;
    float Mouse_Z = 0.0f;
    Enum_VT13_Key_Status Mouse_Left_Key = VT13_Key_Status_FREE;
    Enum_VT13_Key_Status Mouse_Right_Key = VT13_Key_Status_FREE;
    Enum_VT13_Key_Status Mouse_Middle_Key = VT13_Key_Status_FREE;
    Enum_VT13_Key_Status Keyboard_Key[16] = {};
};

class Class_Remote_VT13
{
public:
    void Init(UART_HandleTypeDef *huart);
    void UART_RxCpltCallback(uint8_t *buffer, uint16_t length);
    void TIM_100ms_Alive_PeriodElapsedCallback();
    void TIM_1ms_Calculate_PeriodElapsedCallback();

    inline Enum_VT13_Status Get_Status() const { return Status; }
    inline float Get_Right_X() const { return Data.Right_X; }
    inline float Get_Right_Y() const { return Data.Right_Y; }
    inline float Get_Left_X() const { return Data.Left_X; }
    inline float Get_Left_Y() const { return Data.Left_Y; }
    inline float Get_Right_X_Filtered() const { return Filtered_Right_X; }
    inline float Get_Right_Y_Filtered() const { return Filtered_Right_Y; }
    inline float Get_Left_X_Filtered() const { return Filtered_Left_X; }
    inline float Get_Left_Y_Filtered() const { return Filtered_Left_Y; }
    inline Enum_VT13_Switch_Status Get_Mode_Switch() const { return Data.Mode_Switch; }
    inline Enum_VT13_Key_Status Get_Pause_Key() const { return Data.Pause; }
    inline Enum_VT13_Key_Status Get_Left_Key() const { return Data.Custom_Left; }
    inline Enum_VT13_Key_Status Get_Right_Key() const { return Data.Custom_Right; }
    inline Enum_VT13_Key_Status Get_Trigger() const { return Data.Trigger; }
    inline float Get_Dial() const { return Data.Dial; }
    inline float Get_Wheel() const { return Data.Dial; }
    inline float Get_Mouse_X() const { return Data.Mouse_X; }
    inline float Get_Mouse_Y() const { return Data.Mouse_Y; }
    inline float Get_Mouse_Z() const { return Data.Mouse_Z; }
    inline Enum_VT13_Key_Status Get_Mouse_Left_Key() const { return Data.Mouse_Left_Key; }
    inline Enum_VT13_Key_Status Get_Mouse_Right_Key() const { return Data.Mouse_Right_Key; }
    inline Enum_VT13_Key_Status Get_Mouse_Middle_Key() const { return Data.Mouse_Middle_Key; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_W() const { return Data.Keyboard_Key[VT13_KEY_W]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_S() const { return Data.Keyboard_Key[VT13_KEY_S]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_A() const { return Data.Keyboard_Key[VT13_KEY_A]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_D() const { return Data.Keyboard_Key[VT13_KEY_D]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_SHIFT() const { return Data.Keyboard_Key[VT13_KEY_SHIFT]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_CTRL() const { return Data.Keyboard_Key[VT13_KEY_CTRL]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_Q() const { return Data.Keyboard_Key[VT13_KEY_Q]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_E() const { return Data.Keyboard_Key[VT13_KEY_E]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_R() const { return Data.Keyboard_Key[VT13_KEY_R]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_F() const { return Data.Keyboard_Key[VT13_KEY_F]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_G() const { return Data.Keyboard_Key[VT13_KEY_G]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_Z() const { return Data.Keyboard_Key[VT13_KEY_Z]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_X() const { return Data.Keyboard_Key[VT13_KEY_X]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_C() const { return Data.Keyboard_Key[VT13_KEY_C]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_V() const { return Data.Keyboard_Key[VT13_KEY_V]; }
    inline Enum_VT13_Key_Status Get_Keyboard_Key_B() const { return Data.Keyboard_Key[VT13_KEY_B]; }

    inline uint16_t Get_Raw_Channel_0() const { return static_cast<uint16_t>(Raw.Channel_0); }
    inline uint16_t Get_Raw_Channel_1() const { return static_cast<uint16_t>(Raw.Channel_1); }
    inline uint16_t Get_Raw_Channel_2() const { return static_cast<uint16_t>(Raw.Channel_2); }
    inline uint16_t Get_Raw_Channel_3() const { return static_cast<uint16_t>(Raw.Channel_3); }
    inline uint16_t Get_Raw_Dial() const { return static_cast<uint16_t>(Raw.Dial); }
    inline float Get_Right_X_Raw_Norm() const { return Raw_Right_X_Norm; }
    inline float Get_Right_Y_Raw_Norm() const { return Raw_Right_Y_Norm; }
    inline float Get_Left_X_Raw_Norm() const { return Raw_Left_X_Norm; }
    inline float Get_Left_Y_Raw_Norm() const { return Raw_Left_Y_Norm; }
    inline float Get_Dial_Raw_Norm() const { return Raw_Dial_Norm; }
    inline uint8_t Get_Mode_Switch_Raw() const { return static_cast<uint8_t>(Raw.Mode_SW); }
    inline uint8_t Get_Pause_Key_Raw() const { return static_cast<uint8_t>(Raw.Pause); }
    inline uint8_t Get_Left_Key_Raw() const { return static_cast<uint8_t>(Raw.Switch_1); }
    inline uint8_t Get_Right_Key_Raw() const { return static_cast<uint8_t>(Raw.Switch_2); }
    inline uint8_t Get_Trigger_Raw() const { return static_cast<uint8_t>(Raw.Trig); }
    inline const Struct_VT13_UART_Data &Get_Remote_Packet() const { return Raw; }
    inline uint16_t Get_Keyboard_Key_Raw() const { return Raw.Keyboard_Key; }

private:
    Struct_UART_Manage_Object *UART_Obj = nullptr;
    Enum_VT13_Status Status = VT13_Status_DISABLE;
    uint32_t Alive_Flag = 0;
    uint32_t Alive_Flag_Pre = 0;

    uint8_t Parse_Buffer[128] = {0};
    uint16_t Parse_Len = 0;

    Struct_VT13_UART_Data Raw{};
    Struct_VT13_UART_Data Pre_Raw{};
    Struct_VT13_Data Data{};

    float Filtered_Right_X = 0.0f;
    float Filtered_Right_Y = 0.0f;
    float Filtered_Left_X = 0.0f;
    float Filtered_Left_Y = 0.0f;
    float Filtered_Dial = 0.0f;

    float Raw_Right_X_Norm = 0.0f;
    float Raw_Right_Y_Norm = 0.0f;
    float Raw_Left_X_Norm = 0.0f;
    float Raw_Left_Y_Norm = 0.0f;
    float Raw_Dial_Norm = 0.0f;

    bool Data_Process(uint8_t *rx_data, uint16_t length);
    void Judge_ModeSwitch(Enum_VT13_Switch_Status *sw, uint8_t now, uint8_t pre);
    void Judge_Key(Enum_VT13_Key_Status *key, uint8_t now, uint8_t pre);
    static uint32_t Get_BitsLE(const uint8_t *buf, uint16_t offset, uint8_t len);
    static float Clamp_Norm(float value);
    static float Apply_Analog_Deadband(float value, float deadband);
    static float Lowpass(float prev, float input, float alpha);
};

#endif // C_BOARD_MOD_REMOTE_VT13_H
