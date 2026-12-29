/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : ita_robot.h
  * @brief          : Robot interaction center and whole-machine state manager.
  * @author         : CHAOS
  * @date           : 2026/4/7
  * @version        : v1.1
  ******************************************************************************
  * @attention      : Scheduling is refined based on the re-uploaded User_Files:
  *                   status arbitration stays in 10ms, while gimbal/booster
  *                   target update and calculation are advanced to faster slots.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

#include "task_config.h"
#include "ita_board_link.h"
#include "drv_can.h"
#include "drv_tim.h"
#include "mod_pc_communicate.h"
#include "mod_vision_usb.h"
#include "mod_nuc_communication.h"
#include "mod_vision_calibration.h" // [手眼标定USB 2026-10-06] 独立只读USB姿态上报。
#include "mod_Serial_Debug.h"
#include "../2_Module/IMU/DM_IMU/mod_DM_IMU.h"
#include "../2_Module/IMU/Board_IMU/mod_Board_IMU.h"
#include "mod_referee.h"
#include "mod_Remote_DR16.h"
#include "mod_Remote_VT13.h"
#include "rbt_booster.h"
#include "rbt_gimbal.h"
#include "rbt_dual_yaw_allocator.h"

class Class_Robot
{
public:
    enum Enum_Control_Mode
    {
        RC_CONTROL_MODE = 0,
        KEY_CONTROL_MODE = 1,
    };

    enum Enum_Shoot_Flag
    {
        SHOOT_OFF = 0,
        SHOOT_ON = 1,
        DROP_OUT = 2,
    };

    Class_DR16 DR16;
    Class_Remote_VT13 VT13;
    Class_Referee Referee;
    Class_PC_Communicate PC_Communicate;
    Class_Vision_USB Vision_USB; // 29字节下行/43字节板载姿态上行；与标定互斥。
    Class_NUC_Communication NUC_Communication; // V2 接收与分发，单独自瞄模式不注册
    Class_NUC_Navigation NUC_Navigation;       // 独立的 0x0402 速度快照
    Class_Vision_Calibration Vision_Calibration; // 标定上报与诊断，不参与双yaw控制。
    Class_DM_IMU DM_IMU;
    Class_Board_IMU Board_IMU;
    Class_Board_Link Board_Link;
    Class_Booster Booster;
    Class_Gimbal Gimbal;
    /* [双YAW正式闭环接通 2026-08-02]
     * 修改：交互层汇总遥控、两路YAW反馈和板间状态；完成ACK/armed握手后，协调器同时生成小YAW目标和下板大YAW正式命令。 */
    Class_Dual_Yaw_Allocator Dual_Yaw;

    static void Init();
    static void Loop();

    void TIM_1ms_Calculate_Callback();
    void TIM_2ms_Control_Callback();
    void TIM_10ms_PC_Communication_Callback();
    void TIM_5ms_Big_Yaw_Command_Send_Callback();
    void TIM_10ms_Control_Callback();
    static void TIM_100ms_Alive_PeriodElapsedCallback();
    static void TIM_1000ms_Alive_PeriodElapsedCallback();

    void Status_Control();
    void Gimbal_Control();
    void Dual_Yaw_Control();
    void Booster_Control();
    void NUC_AutoFire_Control();
    void Handle_Standby_Gimbal_State();
    void Refresh_AutoAim_Cache();

    Enum_Control_Mode Robot_Control_Flag = RC_CONTROL_MODE;
    bool Fire_Insurance = false;
    uint8_t Shoot_Flag = SHOOT_OFF;
    bool AutoAim_Flag = false;
    bool AutoAim_User_Enable = false;
    bool AutoAim_Pause_Last_Pressed = false;
    bool Keymouse_Friction_Last_Pressed = false;
    bool NUC_AutoFire_User_Enable = false;
    bool Standby_Mode = true;
    /* [S1上档逆时针自转 2026-09-13]
     * 新增：底盘模式0手动/1逆时针自转/2导航；10ms的Status_Control唯一写入。
     * Standby_Mode保留为启动/失联安全状态，DR16正常三个档位均不再主动待机。 */
    uint8_t Chassis_Control_Mode = BoardLink_Chassis_Mode_MANUAL;
    bool Pitch_Motor_Enabled = false;
    bool Feeder_Locked = true;
    uint8_t Pitch_Enable_Retry_Count = 0;
    uint32_t Pitch_Enable_Last_Tick = 0;
    bool Pitch_Enable_Keepalive_Armed = false;

    float Cached_AutoAim_Yaw = 0.0f;          // 兼容旧调试：当前保存下板360°YAW连续目标
    float Cached_AutoAim_Upper_Yaw = 0.0f;    // 上板有限位YAW目标，送本板Gimbal，最终会被机械限位钳制
    float Cached_AutoAim_Lower_Yaw = 0.0f;    // 下板360°YAW目标，送CAN2 0x313，必须使用连续角
    float Cached_AutoAim_Yaw_Vel = 0.0f;
    float Cached_AutoAim_Pitch = 0.0f;
    uint8_t Cached_AutoAim_Fire = 0U;          // 两种协议解码后的算法发射请求，仍受 S2 仲裁
    bool Algorithm_Fire_Allowed = false;       // S2 下档才允许算法 fire 控制拨弹
    uint8_t Cached_AutoAim_Fire_Flag = SHOOT_OFF;
    bool Cached_AutoAim_Valid = false;
    uint32_t Cached_AutoAim_Last_Tick = 0;
    uint16_t PC_Bullet_Count = 0U;             // 上发给视觉的累计发弹次数
    bool PC_Last_Shoot_Active = false;
};

extern Class_Robot Robot;

#endif /* ITA_ROBOT_H */
