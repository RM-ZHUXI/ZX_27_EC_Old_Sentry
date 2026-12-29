/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Task_Config.cpp
  * @brief          : User task initialization and main loop.
  * @date           : 2026/4/12
  ******************************************************************************
  * @attention      : Updated according to the re-uploaded User_Files. The main
  *                   loop is kept lightweight; deterministic control and PC
  *                   communication are scheduled in fixed timer slots.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "task_config.h"
#include "drv_can.h"
#include "task_callback.h"
#include "mod_Serial_Debug.h"
#include "mod_Vofa.h"
#include "drv_tim.h"
#include "ita_robot.h"
#include <cmath>
#include <cstring>
#include <limits> // [16路PID观测 2026-11-02] 大YAW尚未收到/过期时输出NaN，不用0冒充有效反馈。

bool init_finished = false;
extern Class_Serial_Debug Serial_Debug_Object;
extern mod_Vofa Vofa_Debug_Object;

namespace
{
#if USER_TASK_DEBUG_PITCH_FEEDBACK_ONLY && USER_TASK_ENABLE_VOFA_DEBUG
constexpr uint32_t kUserTaskDebugPeriodMs = 10U;  // STA专用观测100Hz；DMA忙时跳帧，不阻塞控制。
#else
constexpr uint32_t kUserTaskDebugPeriodMs = 50U;  // 旧分组保留50ms，避免多组打印过重。
#endif
}

#if USER_TASK_ENABLE_UART1_DEBUG

static void User_Task_Debug_Output()
{
#if USER_TASK_DEBUG_PITCH_FEEDBACK_ONLY
#if USER_TASK_ENABLE_VOFA_DEBUG
    // [云台/底盘12路观测 2026-12-26] 保留流名/100Hz串口；Pitch速度取当前STA/PID实际计算量。
    // 底盘由下板50Hz采样回传，均为车体前/左/逆时针；超过100ms无完整组输出NaN。
    const float missing = std::numeric_limits<float>::quiet_NaN();
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    const bool chassis_valid = BoardLink_Debug_Info.Chassis_Twist_Valid &&
        BoardLink_Debug_Info.Rx_Chassis_Twist_Count > 0U &&
        now - BoardLink_Debug_Info.Last_Rx_Chassis_Twist_Tick <= 100U;
    const float channels[] = {
        Robot.Gimbal.Get_Target_Pitch(),                                // I0: Pitch目标角 deg
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Deg(),                     // I1: Pitch实际角 deg
        Robot.Gimbal.Pitch_Motor.Get_Control_Speed_Target(),             // I2: Pitch控制目标角速度 deg/s
        Robot.Gimbal.Pitch_Motor.Get_Control_Speed_Feedback(),           // I3: Pitch控制反馈角速度 deg/s
        Robot.Gimbal.Get_Target_Yaw(),                                  // I4: 小YAW目标相对角 deg
        Robot.Gimbal.Get_Debug_Yaw_Feedback_Deg(),                       // I5: 小YAW实际相对角 deg
        chassis_valid ? BoardLink_Debug_Info.Chassis_Twist_Values[0] : missing, // I6: 底盘目标Vx m/s，前正
        chassis_valid ? BoardLink_Debug_Info.Chassis_Twist_Values[1] : missing, // I7: 底盘反馈Vx m/s
        chassis_valid ? BoardLink_Debug_Info.Chassis_Twist_Values[2] : missing, // I8: 底盘目标Vy m/s，左正
        chassis_valid ? BoardLink_Debug_Info.Chassis_Twist_Values[3] : missing, // I9: 底盘反馈Vy m/s
        chassis_valid ? BoardLink_Debug_Info.Chassis_Twist_Values[4] : missing, // I10: 底盘目标Wz rad/s，逆时针正
        chassis_valid ? BoardLink_Debug_Info.Chassis_Twist_Values[5] : missing  // I11: 底盘反馈Wz rad/s，四轮反解
    };
    __set_PRIMASK(primask);
    static_assert(sizeof(channels) / sizeof(channels[0]) == 12U, "Gimbal/chassis telemetry must contain 12 channels");
    static_assert(sizeof(channels) / sizeof(channels[0]) <= mod_Vofa::Max_Channels, "Telemetry exceeds VOFA channel capacity");
    Vofa_Debug_Object.TrySendData(channels, static_cast<int>(sizeof(channels) / sizeof(channels[0])));
#endif
#else
#if USER_TASK_DEBUG_SHOW_YAW_6020
    float yaw_channels[10] =
    {
        Robot.Gimbal.Get_Target_Yaw(),
        Robot.Gimbal.Get_Debug_Yaw_Feedback_Deg(),
        Robot.Gimbal.Get_Angle_Compensate(),
        Robot.Gimbal.Yaw_Motor.Get_Now_Omega(),
        Robot.Gimbal.Yaw_Motor.Get_Now_Current(),
        Robot.Gimbal.Yaw_Motor.Get_Now_Temperature(),
        /* [Small-YAW STA 2026-11-26] STA 模式下 PID_Yaw_Out/In.Get_Out() 恒为0；
         * 这里改为控制器实际的速度目标/电流指令，P-P回退时语义不变。 */
        Robot.Gimbal.Get_Debug_Yaw_Target_Speed(),
        Robot.Gimbal.Get_Debug_Yaw_Current_Cmd(),
        static_cast<float>(Robot.Gimbal.Get_Control_Unlock()),
        static_cast<float>(Robot.Gimbal.Yaw_Motor.Get_Status())
    };
#endif
#if USER_TASK_DEBUG_SHOW_PITCH_4310
    float pitch_channels[8] =
    {
        Robot.Gimbal.Get_Target_Pitch(),
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Deg(),
        Robot.Gimbal.Manual_Pitch_Input,
        Robot.Gimbal.Get_Pitch_Command_Angle(),
        Robot.Gimbal.Pitch_Motor.Get_Data().Vel,
        Robot.Gimbal.Get_Pitch_Gravity_Torque(),
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Source(),
        static_cast<float>(Robot.Gimbal.Get_Pitch_Imu_Feedback_Enable())
    };
#endif


#if USER_TASK_DEBUG_SHOW_FRICTION_RIGHT_3508
    float friction_right_channels[8] =
    {
        Robot.Booster.Target_Friction_Right_Command,
        Robot.Booster.Motor_Friction_Right.Get_Now_Filter_RPM(),
        Robot.Booster.Motor_Friction_Right.Get_Now_Omega(),
        Robot.Booster.Motor_Friction_Right.Get_Now_Current(),
        static_cast<float>(Robot.Booster.Motor_Friction_Right.Get_Now_Temperature()),
        Robot.Booster.Friction_Right_Current_Command,
        static_cast<float>(Robot.Booster.Motor_Friction_Right.Get_Control_Method()),
        static_cast<float>(Robot.Booster.Motor_Friction_Right.Get_Status())
    };
#endif

#if USER_TASK_DEBUG_SHOW_FRICTION_LEFT_3508
    float friction_left_channels[8] =
    {
        Robot.Booster.Target_Friction_Left_Command,
        Robot.Booster.Motor_Friction_Left.Get_Now_Filter_RPM(),
        Robot.Booster.Motor_Friction_Left.Get_Now_Omega(),
        Robot.Booster.Motor_Friction_Left.Get_Now_Current(),
        static_cast<float>(Robot.Booster.Motor_Friction_Left.Get_Now_Temperature()),
        Robot.Booster.Friction_Left_Current_Command,
        static_cast<float>(Robot.Booster.Motor_Friction_Left.Get_Control_Method()),
        static_cast<float>(Robot.Booster.Motor_Friction_Left.Get_Status())
    };
#endif

#if USER_TASK_DEBUG_SHOW_FRICTION_STOP_3508
    float friction_stop_channels[8] =
    {
        static_cast<float>(Robot.Fire_Insurance),
        static_cast<float>(Robot.Booster.Friction_Stop_Kick_Remain_Debug),
        static_cast<float>(Robot.Booster.Friction_Stop_State_Right),
        static_cast<float>(Robot.Booster.Friction_Stop_State_Left),
        Robot.Booster.Motor_Friction_Right.Get_Now_Filter_RPM(),
        Robot.Booster.Motor_Friction_Left.Get_Now_Filter_RPM(),
        Robot.Booster.Friction_Right_Current_Command,
        Robot.Booster.Friction_Left_Current_Command
    };
#endif

#if USER_TASK_DEBUG_SHOW_FEEDER_2006
    float feeder_channels[8] =
    {
        Robot.Booster.Target_Feeder,
        Robot.Booster.Motor_Feeder.Get_Now_Angle(),
        Robot.Booster.Motor_Feeder.Get_Now_Omega(),
        Robot.Booster.Motor_Feeder.Get_Now_Current(),
        static_cast<float>(Robot.Booster.Motor_Feeder.Get_Now_Temperature()),
        Robot.Booster.PID_Feeder.Get_Out(),
        static_cast<float>(Robot.Booster.Motor_Feeder.Get_Control_Method()),
        static_cast<float>(Robot.Booster.Motor_Feeder.Get_Status())
    };
#endif

#if USER_TASK_DEBUG_SHOW_MOTOR_ENABLE
    float motor_enable_channels[5] =
    {
        static_cast<float>(USER_TASK_ENABLE_MOTOR_YAW_6020),
        static_cast<float>(USER_TASK_ENABLE_MOTOR_PITCH_4310),
        static_cast<float>(USER_TASK_ENABLE_MOTOR_FRICTION_RIGHT_3508),
        static_cast<float>(USER_TASK_ENABLE_MOTOR_FRICTION_LEFT_3508),
        static_cast<float>(USER_TASK_ENABLE_MOTOR_FEEDER_2006)
    };
#endif

#if USER_TASK_DEBUG_SHOW_DR16
    float dr16_channels[7] =
    {
        Robot.DR16.Get_Right_X(),
        Robot.DR16.Get_Right_Y(),
        Robot.DR16.Get_Left_X(),
        Robot.DR16.Get_Left_Y(),
        static_cast<float>(Robot.DR16.Get_Left_Switch()),
        static_cast<float>(Robot.DR16.Get_Right_Switch()),
        static_cast<float>(Robot.DR16.Get_Status())
    };
#endif

#if USER_TASK_DEBUG_SHOW_DR16_RAW
    float dr16_raw_channels[6] =
    {
        static_cast<float>(Robot.DR16.Get_Raw_CH0()),
        static_cast<float>(Robot.DR16.Get_Raw_CH1()),
        static_cast<float>(Robot.DR16.Get_Raw_CH2()),
        static_cast<float>(Robot.DR16.Get_Raw_CH3()),
        static_cast<float>(Robot.DR16.Get_Last_Rx_Length()),
        static_cast<float>(HAL_GetTick() - Robot.DR16.Get_Last_Update_Tick())
    };
#endif

#if USER_TASK_DEBUG_SHOW_DR16_COUNT
    float dr16_count_channels[6] =
    {
        static_cast<float>(Robot.DR16.Get_Parse_Count()),
        static_cast<float>(Robot.DR16.Get_UART_Rx_Event_Count()),
        static_cast<float>(Robot.DR16.Get_UART_Error_Count()),
        static_cast<float>(Robot.DR16.Get_UART_Last_Rx_Size()),
        static_cast<float>(Robot.DR16.Get_Valid_Frame_Count()),
        static_cast<float>(Robot.DR16.Get_Invalid_Frame_Count())
    };
#endif
#if USER_TASK_DEBUG_SHOW_DR16_DMA_HEX
    float dr16_dma_hex_channels[18] =
    {
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(0)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(1)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(2)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(3)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(4)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(5)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(6)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(7)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(8)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(9)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(10)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(11)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(12)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(13)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(14)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(15)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(16)),
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Byte(17))
    };
#endif

#if USER_TASK_DEBUG_SHOW_DR16_DMA_META
    float dr16_dma_meta_channels[6] =
    {
        static_cast<float>(Robot.DR16.Get_DMA_Raw_Size()),
        static_cast<float>(HAL_GetTick() - Robot.DR16.Get_DMA_Raw_Tick()),
        static_cast<float>(Robot.DR16.Get_UART_Last_Error_Code()),
        static_cast<float>(Robot.DR16.Get_UART_Last_Status_Reg()),
        static_cast<float>(Robot.DR16.Get_UART_Last_Rx_Size()),
        static_cast<float>(HAL_GetTick() - Robot.DR16.Get_Last_Update_Tick())
    };
#endif
#if USER_TASK_DEBUG_SHOW_DR16_WHEEL
    float dr16_wheel_channels[2] =
    {
        Robot.DR16.Get_Wheel(),
        static_cast<float>(Robot.DR16.Get_Raw_Wheel())
    };
#endif

#if USER_TASK_DEBUG_SHOW_DM4310_DIAG
    float dm4310_diag_channels[8] =
    {
        static_cast<float>(Robot.Gimbal.Pitch_Motor.Get_Err()),
        static_cast<float>(Robot.Gimbal.Pitch_Motor.Get_T_MOS()),
        static_cast<float>(Robot.Gimbal.Pitch_Motor.Get_T_Rotor()),
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Deg(),
        Robot.Gimbal.Pitch_Motor.Get_Data().Vel,
        Robot.Gimbal.Pitch_Motor.Get_Data().Torq,
        static_cast<float>(HAL_GetTick() - Robot.Gimbal.Pitch_Motor.Get_Last_Rx_Tick()),
        static_cast<float>(Robot.Pitch_Motor_Enabled)
    };
#endif

#if USER_TASK_DEBUG_SHOW_CAN_TX
    float can1_1ff_channels[8] = { static_cast<float>(CAN1_0x1ff_Tx_Data[0]), static_cast<float>(CAN1_0x1ff_Tx_Data[1]), static_cast<float>(CAN1_0x1ff_Tx_Data[2]), static_cast<float>(CAN1_0x1ff_Tx_Data[3]), static_cast<float>(CAN1_0x1ff_Tx_Data[4]), static_cast<float>(CAN1_0x1ff_Tx_Data[5]), static_cast<float>(CAN1_0x1ff_Tx_Data[6]), static_cast<float>(CAN1_0x1ff_Tx_Data[7]) };
    float can1_200_channels[8] = { static_cast<float>(CAN1_0x200_Tx_Data[0]), static_cast<float>(CAN1_0x200_Tx_Data[1]), static_cast<float>(CAN1_0x200_Tx_Data[2]), static_cast<float>(CAN1_0x200_Tx_Data[3]), static_cast<float>(CAN1_0x200_Tx_Data[4]), static_cast<float>(CAN1_0x200_Tx_Data[5]), static_cast<float>(CAN1_0x200_Tx_Data[6]), static_cast<float>(CAN1_0x200_Tx_Data[7]) };
    float can2_1ff_channels[8] = { static_cast<float>(CAN2_0x1ff_Tx_Data[0]), static_cast<float>(CAN2_0x1ff_Tx_Data[1]), static_cast<float>(CAN2_0x1ff_Tx_Data[2]), static_cast<float>(CAN2_0x1ff_Tx_Data[3]), static_cast<float>(CAN2_0x1ff_Tx_Data[4]), static_cast<float>(CAN2_0x1ff_Tx_Data[5]), static_cast<float>(CAN2_0x1ff_Tx_Data[6]), static_cast<float>(CAN2_0x1ff_Tx_Data[7]) };
#endif

#if USER_TASK_DEBUG_SHOW_BOARD_IMU_RAW
    float board_imu_raw_channels[7] =
    {
        Robot.Board_IMU.Get_Data().Accel[0],
        Robot.Board_IMU.Get_Data().Accel[1],
        Robot.Board_IMU.Get_Data().Accel[2],
        Robot.Board_IMU.Get_Data().Gyro[0],
        Robot.Board_IMU.Get_Data().Gyro[1],
        Robot.Board_IMU.Get_Data().Gyro[2],
        Robot.Board_IMU.Get_Temperature()
    };
#endif

#if USER_TASK_DEBUG_SHOW_BOARD_IMU_ANGLE
    float board_imu_angle_channels[4] =
    {
        Robot.Board_IMU.Get_Roll(),
        Robot.Board_IMU.Get_Pitch(),
        Robot.Board_IMU.Get_Yaw(),
        Robot.Board_IMU.Get_Yaw_Total()
    };
#endif

#if USER_TASK_DEBUG_SHOW_BOARD_IMU_CTRL
    /*
     * bmi088_ctrl 通道定义：
     * [0] board_pitch_raw_deg        板载 IMU 解算后的 PITCH 角
     * [1] board_pitch_filtered_deg   云台控制实际使用的滤波 PITCH 角
     * [2] board_gyro_y_raw_dps       板载 IMU Y 轴角速度，BOARD_IMU 模式下用于 PITCH 速度反馈
     * [3] pitch_imu_rate_fb_dps      映射/滤波后送入 PITCH 速度环的 IMU 角速度
     * [4] board_yaw_raw_deg          板载 IMU 原始 YAW 角（观察用）
     * [5] board_yaw_filtered_deg     板载 IMU 控制前滤波后的 YAW 角
     * [6] pitch_imu_source           PITCH IMU 源：0=None, 1=DM_IMU, 2=Board_IMU
     * [7] board_imu_alive            板载 IMU 是否在线
     */
    float board_imu_ctrl_channels[8] =
    {
        Robot.Board_IMU.Get_Pitch(),
        Robot.Gimbal.Get_Board_Imu_Pitch_Filtered_Deg(),
        Robot.Board_IMU.Get_Gyro_Y_Dps(),
        Robot.Gimbal.Get_Debug_Pitch_Imu_Rate_Dps(),
        Robot.Board_IMU.Get_Yaw(),
        Robot.Gimbal.Get_Board_Imu_Yaw_Filtered_Deg(),
        static_cast<float>(Robot.Gimbal.Get_Pitch_Imu_Source()),
        static_cast<float>(Robot.Board_IMU.Is_Alive(50U, HAL_GetTick()))
    };
#endif

#if USER_TASK_DEBUG_SHOW_BOARD_IMU_DIAG
    const uint32_t board_imu_now = HAL_GetTick();
    float board_imu_diag_channels[6] =
    {
        static_cast<float>(Robot.Board_IMU.Is_Init_OK()),
        static_cast<float>(Robot.Board_IMU.Is_Alive(50U, board_imu_now)),
        static_cast<float>(Robot.Board_IMU.Get_Diag().Acc_Chip_Id),
        static_cast<float>(Robot.Board_IMU.Get_Diag().Gyro_Chip_Id),
        static_cast<float>(Robot.Board_IMU.Get_Diag().Update_Count),
        static_cast<float>(board_imu_now - Robot.Board_IMU.Get_Last_Update_Tick())
    };
#endif

#if USER_TASK_DEBUG_SHOW_BOARD_IMU_YAW_ANALYSIS
    const uint32_t board_imu_yaw_now = HAL_GetTick();
    float board_imu_yaw_analysis_channels[6] =
    {
        Robot.Board_IMU.Get_Yaw(),
        Robot.Gimbal.Get_Board_Imu_Yaw_Filtered_Deg(),
        Robot.Board_IMU.Get_Yaw_Total(),
        Robot.Board_IMU.Get_Gyro_Z_Dps(),
        Robot.Board_IMU.Get_Gyro_Z_Raw_Dps(),
        static_cast<float>(board_imu_yaw_now - Robot.Board_IMU.Get_Last_Update_Tick())
    };
#endif

#if USER_TASK_DEBUG_SHOW_BOARD_IMU_BIAS_TEMP
    // IMU分阶段观测：短临界区获取快照，恢复中断后再格式化和发送。
    const uint32_t imu_debug_primask = __get_PRIMASK();
    __disable_irq();

    float board_imu_bias_temp_channels[16] =
    {
        Robot.Board_IMU.Get_Gyro_Z_Raw_Dps(),
        Robot.Board_IMU.Get_Gyro_Offset_Z_Dps(),
        Robot.Board_IMU.Get_Gyro_Z_Dps(),
        Robot.Board_IMU.Get_Temperature(),
        static_cast<float>(Robot.Board_IMU.Get_Diag().Stationary_Hold_Ms),
        static_cast<float>(Robot.Board_IMU.Get_Diag().Auto_Calib_Sample_Count),
        static_cast<float>(Robot.Board_IMU.Get_Diag().Auto_Calib_State),
        static_cast<float>(Robot.Board_IMU.Is_Auto_Calibrated()),
        static_cast<float>(Robot.Board_IMU.Is_Stationary()),
        static_cast<float>(Robot.Board_IMU.Is_Online_Bias_Tracking()), // 9

        // 新增10～15通道。
        Robot.Board_IMU.Get_LowPass_Gyro_Z_Dps(),         // 10 低通后角速度
        Robot.Board_IMU.Get_Diag().Kalman_Bias_Dps[2],    // 11 MEKF内部Z零偏
        Robot.Board_IMU.Get_Kalman_Gyro_Z_Dps(),          // 12 预测实际使用的角速度
        Robot.Board_IMU.Get_Yaw_Total_Raw(),             // 13 最终连续Yaw
        static_cast<float>(
            Robot.Board_IMU.Get_Last_Update_Tick()),     // 14 更新时间，ms
        static_cast<float>(Robot.Board_IMU.Is_Kalman_Ready()) // 15 MEKF就绪
    };

    __set_PRIMASK(imu_debug_primask);
#endif

#if USER_TASK_DEBUG_SHOW_IMU
    float imu_channels[4] =
    {
#if USER_TASK_ENABLE_DM_IMU
        Robot.DM_IMU.Get_Yaw(),
        Robot.DM_IMU.Get_Pitch(),
        static_cast<float>(Robot.DM_IMU.Get_Yaw_Total()),
#else
        0.0f, 0.0f, 0.0f,
#endif
        static_cast<float>(USER_TASK_ENABLE_GIMBAL_IMU_FEEDBACK)
    };
#endif

#if USER_TASK_DEBUG_SHOW_IMU_DIAG
    const uint32_t now_tick = HAL_GetTick();
    float imu_diag_channels[8] =
    {
#if USER_TASK_ENABLE_DM_IMU
        Robot.DM_IMU.Get_Roll(),
        static_cast<float>(Robot.DM_IMU.Get_Request_Count()),
        static_cast<float>(Robot.DM_IMU.Get_Rx_Count()),
        static_cast<float>(Robot.DM_IMU.Get_Rx_Age(now_tick)),
        static_cast<float>(Robot.DM_IMU.Is_Alive(20U, now_tick)),
        static_cast<float>(Robot.DM_IMU.Get_Diag().Last_StdId),
        static_cast<float>(Robot.DM_IMU.Get_Diag().Last_Raw[0]),
        static_cast<float>(Robot.DM_IMU.Get_Diag().Last_Raw[2]),
#else
        0.0f, 0.0f, 0.0f, 999999.0f, 0.0f, 0.0f, 0.0f, 0.0f,
#endif
    };
#endif

#if USER_TASK_DEBUG_SHOW_IMU_EFFECT
    float imu_effect_channels[8] =
    {
#if USER_TASK_ENABLE_DM_IMU
        static_cast<float>(Robot.DM_IMU.Is_Alive()),
        Robot.DM_IMU.Get_Yaw(),
        static_cast<float>(Robot.DM_IMU.Get_Yaw_Total()),
        Robot.Gimbal.Yaw_Motor.Get_Now_Angle_Deg(),
        Robot.Gimbal.Get_Angle_Compensate(),
        -Robot.DM_IMU.Get_Pitch(),
        Robot.Gimbal.Pitch_Motor.Get_Data().Pos,
        Robot.Gimbal.Get_Target_Pitch() - (-Robot.DM_IMU.Get_Pitch()),
#else
        0.0f, 0.0f, 0.0f, Robot.Gimbal.Yaw_Motor.Get_Now_Angle_Deg(), Robot.Gimbal.Get_Angle_Compensate(), 0.0f, Robot.Gimbal.Pitch_Motor.Get_Data().Pos, 0.0f,
#endif
    };
#endif

#if USER_TASK_DEBUG_SHOW_STATE
    float state_channels[9] =
    {
        static_cast<float>(Robot.Standby_Mode),
        static_cast<float>(Robot.Robot_Control_Flag),
        static_cast<float>(Robot.Fire_Insurance),
        static_cast<float>(Robot.Shoot_Flag),
        static_cast<float>(Robot.Booster.Feeder_Locked),
        static_cast<float>(Robot.Pitch_Motor_Enabled),
        static_cast<float>(Robot.AutoAim_Flag),
        static_cast<float>(Robot.Gimbal.Key_Mode_Enable),
        static_cast<float>(Robot.Gimbal.AutoAim_Enable)
    };
#endif
#if USER_TASK_DEBUG_SHOW_GIMBAL_PID
    float gimbal_pid_channels[16] =
    {
        Robot.Gimbal.Get_Target_Yaw(),
        Robot.Gimbal.Get_Debug_Yaw_Feedback_Deg(),
        Robot.Gimbal.Get_Debug_Yaw_Target_Speed(),
        Robot.Gimbal.Get_Debug_Yaw_Current_Cmd(),
        /* [Small-YAW STA 2026-11-26] STA 模式下通道4/5显示 lambda/k1；k2/phi 见 YAW_LINEAR_STA.md。
         * k2=0 时积分项不参与，仍需在源码里改 Gimbal_Tune::YAW_STA_*。 */
        Gimbal_Tune::YAW_USE_LINEAR_STA ? Gimbal_Tune::YAW_STA_LAMBDA : Robot.Gimbal.PID_Yaw_Out.Get_K_P(),
        Gimbal_Tune::YAW_USE_LINEAR_STA ? Gimbal_Tune::YAW_STA_K1 : Robot.Gimbal.PID_Yaw_In.Get_K_P(),
        Robot.Gimbal.Get_Target_Pitch(),
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Deg(),
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Dps(),
        Robot.Gimbal.Get_Debug_Pitch_Target_Speed(),
        Robot.Gimbal.Get_Debug_Pitch_Current_Cmd(),
        Gimbal_Tune::PITCH_USE_LINEAR_STA ? Gimbal_Tune::PITCH_STA_LAMBDA : Robot.Gimbal.Pitch_Motor.Get_Angle_PID().Get_K_P(),
        Gimbal_Tune::PITCH_USE_LINEAR_STA ? Gimbal_Tune::PITCH_STA_K1 : Robot.Gimbal.Pitch_Motor.Get_Speed_PID().Get_K_P(),
        Gimbal_Tune::PITCH_USE_LINEAR_STA ? Gimbal_Tune::PITCH_STA_K2 : Robot.Gimbal.Pitch_Motor.Get_Speed_PID().Get_K_I(),
        Gimbal_Tune::PITCH_USE_LINEAR_STA ? Gimbal_Tune::PITCH_STA_BOUNDARY_DPS : Robot.Gimbal.Pitch_Motor.Get_Speed_PID().Get_K_D(),
        static_cast<float>(Robot.Gimbal.Get_Use_Imu_Control())
    };
#endif

#if USER_TASK_DEBUG_SHOW_GIMBAL_HOME
    float gimbal_home_channels[12] =
    {
        Robot.Gimbal.Get_Debug_Yaw_Encoder_Deg(),
        Robot.Gimbal.Get_Debug_Yaw_Home_Target(),
        Robot.Gimbal.Get_Debug_Pitch_Encoder_Deg(),
        Robot.Gimbal.Get_Debug_Pitch_Home_Target(),
        Robot.Gimbal.Get_Debug_Imu_Yaw_Rel_Deg(),
        Robot.Gimbal.Get_Debug_Imu_Pitch_Rel_Deg(),
        static_cast<float>(Robot.Gimbal.Get_Standby_Mode()),
        static_cast<float>(Robot.Gimbal.Get_Homing_Active()),
        static_cast<float>(Robot.Gimbal.Get_Control_Unlock()),
        static_cast<float>(Robot.Gimbal.Get_Use_Imu_Control()),
        static_cast<float>(HAL_GetTick() - Robot.Gimbal.Pitch_Motor.Get_Last_Rx_Tick()),
        static_cast<float>(HAL_GetTick() - Robot.DM_IMU.Get_Last_Rx_Tick())
    };
#endif

#if USER_TASK_DEBUG_SHOW_VT13
    float vt13_channels[12] =
    {
        static_cast<float>(Robot.VT13.Get_Status()),
        static_cast<float>(Robot.VT13.Get_Raw_Channel_0()),
        static_cast<float>(Robot.VT13.Get_Raw_Channel_1()),
        Robot.VT13.Get_Right_X_Raw_Norm(),
        Robot.VT13.Get_Right_Y_Raw_Norm(),
        Robot.VT13.Get_Right_X(),
        Robot.VT13.Get_Right_Y(),
        Robot.Gimbal.Manual_Pitch_Input,
        static_cast<float>(Robot.VT13.Get_Mode_Switch_Raw()),
        Robot.VT13.Get_Dial_Raw_Norm(),
        Robot.VT13.Get_Dial(),
        static_cast<float>(HAL_GetTick() - Robot.Gimbal.Pitch_Motor.Get_Last_Rx_Tick())
    };
#endif

#if USER_TASK_DEBUG_GROUP_REMOTE_VT13_ANALOG
    float vt13_analog_channels[10] =
    {
        static_cast<float>(Robot.VT13.Get_Status()),
        Robot.VT13.Get_Left_X_Raw_Norm(),
        Robot.VT13.Get_Left_Y_Raw_Norm(),
        Robot.VT13.Get_Right_X_Raw_Norm(),
        Robot.VT13.Get_Right_Y_Raw_Norm(),
        Robot.VT13.Get_Left_X(),
        Robot.VT13.Get_Left_Y(),
        Robot.VT13.Get_Right_X(),
        Robot.VT13.Get_Right_Y(),
        Robot.VT13.Get_Dial()
    };
#endif

#if USER_TASK_DEBUG_GROUP_REMOTE_VT13_KEYMOUSE
    float vt13_keymouse_channels[11] =
    {
        static_cast<float>(Robot.VT13.Get_Mode_Switch_Raw()),
        static_cast<float>(Robot.VT13.Get_Trigger_Raw()),
        static_cast<float>(Robot.VT13.Get_Pause_Key_Raw()),
        static_cast<float>(Robot.VT13.Get_Left_Key_Raw()),
        static_cast<float>(Robot.VT13.Get_Right_Key_Raw()),
        static_cast<float>(Robot.VT13.Get_Mouse_Left_Key()),
        static_cast<float>(Robot.VT13.Get_Mouse_Right_Key()),
        static_cast<float>(Robot.VT13.Get_Mouse_Middle_Key()),
        Robot.VT13.Get_Mouse_X(),
        Robot.VT13.Get_Mouse_Y(),
        Robot.VT13.Get_Mouse_Z()
    };
#endif

#if USER_TASK_DEBUG_GROUP_REMOTE_VT13_KEYBOARD
    float vt13_keyboard_channels[16] =
    {
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_W()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_S()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_A()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_D()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_SHIFT()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_CTRL()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_Q()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_E()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_R()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_F()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_G()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_Z()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_X()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_C()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_V()),
        static_cast<float>(Robot.VT13.Get_Keyboard_Key_B())
    };
#endif

#if USER_TASK_DEBUG_GROUP_BOARD_LINK_TX
    /* [S1上档逆时针自转 2026-09-13]
     * 修改：所有byte3观测显示chassis_mode枚举0/1/2，不再除以100或标为右摇杆量。
     * board_tx_analog第3/7通道及原i8第2通道现在表示模式，不表示速度。 */
    float board_link_tx_control_channels[8] =
    {
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.robot_status),
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.left_x) / 100.0f,
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.left_y) / 100.0f,
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.chassis_mode),
        // 通道4/5：小YAW相对大YAW角度deg / 角速度rad/s，与0x310同源。
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.small_yaw_relative_angle_cdeg) / 100.0f,
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.small_yaw_relative_rate_mradps) / 1000.0f,
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.left_x),
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.chassis_mode)
    };

    const uint8_t *board_link_tx_bytes = reinterpret_cast<const uint8_t *>(&BoardLink_Debug_Info.Tx_Control);
    float board_link_tx_raw_channels[8] =
    {
        static_cast<float>(board_link_tx_bytes[0]),
        static_cast<float>(board_link_tx_bytes[1]),
        static_cast<float>(board_link_tx_bytes[2]),
        static_cast<float>(board_link_tx_bytes[3]),
        static_cast<float>(board_link_tx_bytes[4]),
        static_cast<float>(board_link_tx_bytes[5]),
        static_cast<float>(board_link_tx_bytes[6]),
        static_cast<float>(board_link_tx_bytes[7])
    };

    float board_link_tx_i8_channels[4] =
    {
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.left_x),
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.left_y),
        // [2026-09-13] 通道2显示底盘模式0手动/1逆时针自转/2导航。
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.chassis_mode),
        static_cast<float>(BoardLink_Debug_Info.Tx_Control.robot_status)
    };
#endif

#if USER_TASK_DEBUG_GROUP_BOARD_LINK_RX
    // board_link_rx_heat: HeatMax, HeatCD, HeatNow, ChassisPowerMax, rx_age_ms
    float board_link_rx_heat_channels[5] =
    {
        static_cast<float>(BoardLink_Debug_Info.Rx_Shooter_Heat.shooter_barrel_heat_limit),
        static_cast<float>(BoardLink_Debug_Info.Rx_Shooter_Heat.shooter_barrel_cooling_value),
        static_cast<float>(BoardLink_Debug_Info.Rx_Shooter_Heat.shooter_17mm_barrel_heat),
        static_cast<float>(BoardLink_Debug_Info.Rx_Shooter_Heat.chassis_power_limit),
        static_cast<float>(HAL_GetTick() - BoardLink_Debug_Info.Last_Rx_Shooter_Heat_Tick)
    };
#endif

#if USER_TASK_DEBUG_GROUP_BOARD_LINK_DIAG
    float board_link_diag_channels[5] =
    {
        static_cast<float>(BoardLink_Debug_Info.Tx_Control_Count),
        static_cast<float>(BoardLink_Debug_Info.Rx_Shooter_Heat_Count),
        static_cast<float>(HAL_GetTick() - BoardLink_Debug_Info.Last_Tx_Control_Tick),
        static_cast<float>(HAL_GetTick() - BoardLink_Debug_Info.Last_Rx_Shooter_Heat_Tick),
        static_cast<float>(Robot.Board_Link.Is_Referee_Link_Online())
    };
#endif

#if USER_TASK_DEBUG_SHOW_CAN1_RX
    const uint32_t can1_rx_last_tick = User_Task_Get_CAN1_Rx_Last_Tick();
    float can1_rx_channels[8] =
    {
        static_cast<float>(User_Task_Get_CAN1_Rx_Total_Count()),
        static_cast<float>(User_Task_Get_CAN1_Rx_Feeder_Count()),
        static_cast<float>(User_Task_Get_CAN1_Rx_Friction_Left_Count()),
        static_cast<float>(User_Task_Get_CAN1_Rx_Friction_Right_Count()),
        static_cast<float>(User_Task_Get_CAN1_Rx_Board_Link_Count()),
        static_cast<float>(User_Task_Get_CAN1_Rx_Last_StdId()),
        static_cast<float>(User_Task_Get_CAN1_Rx_Last_DLC()),
        static_cast<float>((can1_rx_last_tick == 0U) ? 999999U : (HAL_GetTick() - can1_rx_last_tick))
    };
#endif

#if USER_TASK_ENABLE_VOFA_DEBUG
#if USER_TASK_DEBUG_SHOW_YAW_6020
    Vofa_Debug_Object.SendDataWithLabel("motor_yaw_6020", yaw_channels, 10);
#endif
#if USER_TASK_DEBUG_SHOW_PITCH_4310
    Vofa_Debug_Object.SendDataWithLabel("pitch_ctrl", pitch_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_FRICTION_RIGHT_3508
    Vofa_Debug_Object.SendDataWithLabel("motor_fric_r_3508", friction_right_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_FRICTION_LEFT_3508
    Vofa_Debug_Object.SendDataWithLabel("motor_fric_l_3508", friction_left_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_FRICTION_STOP_3508
    Vofa_Debug_Object.SendDataWithLabel("fric_stop", friction_stop_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_FEEDER_2006
    Vofa_Debug_Object.SendDataWithLabel("motor_feeder_2006", feeder_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_MOTOR_ENABLE
    Vofa_Debug_Object.SendDataWithLabel("motor_en", motor_enable_channels, 5);
#endif
#if USER_TASK_DEBUG_SHOW_DR16
    Vofa_Debug_Object.SendDataWithLabel("dr16", dr16_channels, 7);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_RAW
    Vofa_Debug_Object.SendDataWithLabel("dr16_raw", dr16_raw_channels, 6);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_COUNT
    Vofa_Debug_Object.SendDataWithLabel("dr16_cnt", dr16_count_channels, 6);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_DMA_HEX
    Vofa_Debug_Object.SendDataWithLabel("dr16_dma_hex", dr16_dma_hex_channels, 18);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_DMA_META
    Vofa_Debug_Object.SendDataWithLabel("dr16_dma_meta", dr16_dma_meta_channels, 6);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_WHEEL
    Vofa_Debug_Object.SendDataWithLabel("dr16_wheel", dr16_wheel_channels, 2);
#endif
#if USER_TASK_DEBUG_SHOW_DM4310_DIAG
    Vofa_Debug_Object.SendDataWithLabel("motor_pitch_4310", dm4310_diag_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_CAN_TX
    Vofa_Debug_Object.SendDataWithLabel("can1_1ff", can1_1ff_channels, 8);
    Vofa_Debug_Object.SendDataWithLabel("can1_200", can1_200_channels, 8);
    Vofa_Debug_Object.SendDataWithLabel("can2_1ff", can2_1ff_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_CAN1_RX
    Vofa_Debug_Object.SendDataWithLabel("can1_rx", can1_rx_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_RAW
    Vofa_Debug_Object.SendDataWithLabel("bmi088_raw", board_imu_raw_channels, 7);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_ANGLE
    Vofa_Debug_Object.SendDataWithLabel("bmi088_ang", board_imu_angle_channels, 4);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_CTRL
    Vofa_Debug_Object.SendDataWithLabel("bmi088_ctrl", board_imu_ctrl_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_DIAG
    Vofa_Debug_Object.SendDataWithLabel("bmi088_diag", board_imu_diag_channels, 6);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_YAW_ANALYSIS
    Vofa_Debug_Object.SendDataWithLabel("bmi088_yaw", board_imu_yaw_analysis_channels, 6);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_BIAS_TEMP
    Vofa_Debug_Object.SendDataWithLabel("bmi088_bias", board_imu_bias_temp_channels, 16);
#endif
#if USER_TASK_DEBUG_SHOW_IMU
    Vofa_Debug_Object.SendDataWithLabel("imu", imu_channels, 4);
#endif
#if USER_TASK_DEBUG_SHOW_IMU_DIAG
    Vofa_Debug_Object.SendDataWithLabel("imu_diag", imu_diag_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_IMU_EFFECT
    Vofa_Debug_Object.SendDataWithLabel("imu_effect", imu_effect_channels, 8);
#endif
#if USER_TASK_DEBUG_SHOW_STATE
    Vofa_Debug_Object.SendDataWithLabel("state", state_channels, 9);
#endif
#if USER_TASK_DEBUG_GROUP_REMOTE_VT13_ANALOG
    Vofa_Debug_Object.SendDataWithLabel("remote_vt13_analog", vt13_analog_channels, 10);
#endif
#if USER_TASK_DEBUG_GROUP_REMOTE_VT13_KEYMOUSE
    Vofa_Debug_Object.SendDataWithLabel("remote_vt13_keymouse", vt13_keymouse_channels, 11);
#endif
#if USER_TASK_DEBUG_GROUP_REMOTE_VT13_KEYBOARD
    Vofa_Debug_Object.SendDataWithLabel("remote_vt13_keyboard", vt13_keyboard_channels, 16);
#endif
#if USER_TASK_DEBUG_GROUP_BOARD_LINK_TX
    Vofa_Debug_Object.SendDataWithLabel("board_tx_ctrl", board_link_tx_control_channels, 8);
    Vofa_Debug_Object.SendDataWithLabel("board_tx_raw", board_link_tx_raw_channels, 8);
    Vofa_Debug_Object.SendDataWithLabel("board_tx_i8", board_link_tx_i8_channels, 4);
#endif
#if USER_TASK_DEBUG_GROUP_BOARD_LINK_RX
    Vofa_Debug_Object.SendDataWithLabel("board_rx_heat", board_link_rx_heat_channels, 5);
#endif
#if USER_TASK_DEBUG_GROUP_BOARD_LINK_DIAG
    Vofa_Debug_Object.SendDataWithLabel("board_link_diag", board_link_diag_channels, 5);
#endif
#if USER_TASK_DEBUG_SHOW_VT13
    Vofa_Debug_Object.SendDataWithLabel("vt13", vt13_channels, 12);
#endif
#endif

#if USER_TASK_ENABLE_SERIAL_TEXT_DEBUG
    const uint32_t pitch_imu_now = HAL_GetTick();
    Serial_Debug_Object.Printf(
        "pitch_imu_check:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
        Robot.Gimbal.Get_Target_Pitch(),
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Deg(),
        Robot.Gimbal.Get_Target_Pitch() - Robot.Gimbal.Get_Debug_Pitch_Feedback_Deg(),
        Robot.Gimbal.Get_Debug_Pitch_Current_Cmd(),
        Robot.Gimbal.Get_Debug_Pitch_Target_Speed(),
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Dps(),
        Robot.Gimbal.Get_Pitch_Gravity_Torque(),
        Robot.Gimbal.Manual_Pitch_Input,
        Robot.Board_IMU.Get_Roll(),
        Robot.Board_IMU.Get_Pitch(),
        Robot.Gimbal.Get_Board_Imu_Pitch_Filtered_Deg(),
        Robot.Gimbal.Get_Debug_Pitch_Imu_Map_Deg(),
        Robot.Board_IMU.Get_Gyro_X_Dps(),
        Robot.Board_IMU.Get_Gyro_Y_Dps(),
        Robot.Board_IMU.Get_Gyro_Z_Dps(),
        Robot.Gimbal.Get_Debug_Pitch_Imu_Rate_Dps(),
        Robot.Gimbal.Get_Debug_Pitch_Encoder_Deg(),
        Robot.Gimbal.Pitch_Motor.Get_Data().Vel,
        Robot.Gimbal.Pitch_Motor.Get_Data().Torq,
        Robot.Gimbal.Get_Debug_Pitch_Feedback_Source(),
        static_cast<float>(Robot.Gimbal.Get_Pitch_Imu_Feedback_Enable()),
        static_cast<float>(Robot.Gimbal.Get_Pitch_Imu_Ready()),
        static_cast<float>(Robot.Gimbal.Get_Use_Pitch_Imu_Control()),
        static_cast<float>(Robot.Gimbal.Get_Control_Unlock()),
        static_cast<float>(Robot.Board_IMU.Is_Alive(50U, pitch_imu_now)),
        static_cast<float>(pitch_imu_now - Robot.Board_IMU.Get_Last_Update_Tick()),
        static_cast<float>(pitch_imu_now - Robot.Gimbal.Pitch_Motor.Get_Last_Rx_Tick()),
        static_cast<float>(Robot.Gimbal.Get_Standby_Mode()),
        static_cast<float>(Robot.Gimbal.Get_Homing_Active()));
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_RAW
    Serial_Debug_Object.Printf("bmi088_raw:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                               board_imu_raw_channels[0], board_imu_raw_channels[1], board_imu_raw_channels[2],
                               board_imu_raw_channels[3], board_imu_raw_channels[4], board_imu_raw_channels[5], board_imu_raw_channels[6]);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_ANGLE
    Serial_Debug_Object.Printf("bmi088_ang:%.3f,%.3f,%.3f,%.3f\n",
                               board_imu_angle_channels[0], board_imu_angle_channels[1], board_imu_angle_channels[2], board_imu_angle_channels[3]);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_CTRL
        Serial_Debug_Object.Printf("bmi088_ctrl:%.3f,%.3f,%.3f,%.3f,%.0f,%.0f,%.0f,%.0f\n",
                               board_imu_ctrl_channels[0], board_imu_ctrl_channels[1], board_imu_ctrl_channels[2],
                               board_imu_ctrl_channels[3], board_imu_ctrl_channels[4], board_imu_ctrl_channels[5],
                               board_imu_ctrl_channels[6], board_imu_ctrl_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_DIAG
    Serial_Debug_Object.Printf("bmi088_diag:%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
                               board_imu_diag_channels[0], board_imu_diag_channels[1], board_imu_diag_channels[2],
                               board_imu_diag_channels[3], board_imu_diag_channels[4], board_imu_diag_channels[5]);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_YAW_ANALYSIS
    Serial_Debug_Object.Printf("bmi088_yaw:%.3f,%.3f,%.3f,%.3f,%.3f,%.0f\n",
                               board_imu_yaw_analysis_channels[0], board_imu_yaw_analysis_channels[1], board_imu_yaw_analysis_channels[2],
                               board_imu_yaw_analysis_channels[3], board_imu_yaw_analysis_channels[4], board_imu_yaw_analysis_channels[5]);
#endif
#if USER_TASK_DEBUG_SHOW_BOARD_IMU_BIAS_TEMP
    Serial_Debug_Object.Printf("bmi088_bias:%.3f,%.3f,%.3f,%.3f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
                               board_imu_bias_temp_channels[0], board_imu_bias_temp_channels[1], board_imu_bias_temp_channels[2],
                               board_imu_bias_temp_channels[3], board_imu_bias_temp_channels[4], board_imu_bias_temp_channels[5],
                               board_imu_bias_temp_channels[6], board_imu_bias_temp_channels[7],
                               board_imu_bias_temp_channels[8], board_imu_bias_temp_channels[9]);
#endif
#if USER_TASK_DEBUG_SHOW_GIMBAL
        Serial_Debug_Object.Printf("motor_yaw_6020:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%.0f\n",
                               yaw_channels[0], yaw_channels[1], yaw_channels[2], yaw_channels[3], yaw_channels[4], yaw_channels[5], yaw_channels[6], yaw_channels[7], yaw_channels[8], yaw_channels[9]);
    Serial_Debug_Object.Printf("pitch_ctrl:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%.0f\n",
                               pitch_channels[0], pitch_channels[1], pitch_channels[2], pitch_channels[3], pitch_channels[4], pitch_channels[5], pitch_channels[6], pitch_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_FRICTION_RIGHT_3508
        Serial_Debug_Object.Printf("motor_fric_r_3508:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%.0f\n",
                               friction_right_channels[0], friction_right_channels[1], friction_right_channels[2], friction_right_channels[3], friction_right_channels[4], friction_right_channels[5], friction_right_channels[6], friction_right_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_FRICTION_LEFT_3508
        Serial_Debug_Object.Printf("motor_fric_l_3508:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%.0f\n",
                               friction_left_channels[0], friction_left_channels[1], friction_left_channels[2], friction_left_channels[3], friction_left_channels[4], friction_left_channels[5], friction_left_channels[6], friction_left_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_FRICTION_STOP_3508
    Serial_Debug_Object.Printf("fric_stop:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                               friction_stop_channels[0], friction_stop_channels[1], friction_stop_channels[2], friction_stop_channels[3],
                               friction_stop_channels[4], friction_stop_channels[5], friction_stop_channels[6], friction_stop_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_FEEDER_2006
        Serial_Debug_Object.Printf("motor_feeder_2006:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%.0f\n",
                               feeder_channels[0], feeder_channels[1], feeder_channels[2], feeder_channels[3], feeder_channels[4], feeder_channels[5], feeder_channels[6], feeder_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_MOTOR_ENABLE
    Serial_Debug_Object.Printf("motor_en:%d,%d,%d,%d,%d\n",
                               USER_TASK_ENABLE_MOTOR_YAW_6020,
                               USER_TASK_ENABLE_MOTOR_PITCH_4310,
                               USER_TASK_ENABLE_MOTOR_FRICTION_RIGHT_3508,
                               USER_TASK_ENABLE_MOTOR_FRICTION_LEFT_3508,
                               USER_TASK_ENABLE_MOTOR_FEEDER_2006);
#endif
#if USER_TASK_DEBUG_SHOW_DR16
    Serial_Debug_Object.Printf("dr16:%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f\n",
                               dr16_channels[0], dr16_channels[1], dr16_channels[2], dr16_channels[3], dr16_channels[4], dr16_channels[5], dr16_channels[6]);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_RAW
    Serial_Debug_Object.Printf("dr16_raw:%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
                               dr16_raw_channels[0], dr16_raw_channels[1], dr16_raw_channels[2], dr16_raw_channels[3], dr16_raw_channels[4], dr16_raw_channels[5]);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_COUNT
    Serial_Debug_Object.Printf("dr16_cnt:%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
                               dr16_count_channels[0], dr16_count_channels[1], dr16_count_channels[2], dr16_count_channels[3], dr16_count_channels[4], dr16_count_channels[5]);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_DMA_HEX
    Serial_Debug_Object.Printf("dr16_dma_hex:%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\n",
                               (unsigned)Robot.DR16.Get_DMA_Raw_Byte(0), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(1), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(2), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(3),
                               (unsigned)Robot.DR16.Get_DMA_Raw_Byte(4), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(5), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(6), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(7),
                               (unsigned)Robot.DR16.Get_DMA_Raw_Byte(8), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(9), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(10), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(11),
                               (unsigned)Robot.DR16.Get_DMA_Raw_Byte(12), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(13), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(14), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(15),
                               (unsigned)Robot.DR16.Get_DMA_Raw_Byte(16), (unsigned)Robot.DR16.Get_DMA_Raw_Byte(17));
#endif
#if USER_TASK_DEBUG_SHOW_DR16_DMA_META
    Serial_Debug_Object.Printf("dr16_dma_meta:%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
                               dr16_dma_meta_channels[0], dr16_dma_meta_channels[1], dr16_dma_meta_channels[2], dr16_dma_meta_channels[3], dr16_dma_meta_channels[4], dr16_dma_meta_channels[5]);
#endif
#if USER_TASK_DEBUG_SHOW_DR16_WHEEL
    Serial_Debug_Object.Printf("dr16_wheel:%.3f,%.0f\n", dr16_wheel_channels[0], dr16_wheel_channels[1]);
#endif
#if USER_TASK_DEBUG_SHOW_DM4310_DIAG
        Serial_Debug_Object.Printf("motor_pitch_4310:%.0f,%.0f,%.0f,%.3f,%.3f,%.3f,%.0f,%.1f\n",
                               dm4310_diag_channels[0], dm4310_diag_channels[1], dm4310_diag_channels[2], dm4310_diag_channels[3], dm4310_diag_channels[4], dm4310_diag_channels[5], dm4310_diag_channels[6], dm4310_diag_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_CAN_TX
    Serial_Debug_Object.Printf("can1_1ff:%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\n",
                               CAN1_0x1ff_Tx_Data[0], CAN1_0x1ff_Tx_Data[1], CAN1_0x1ff_Tx_Data[2], CAN1_0x1ff_Tx_Data[3], CAN1_0x1ff_Tx_Data[4], CAN1_0x1ff_Tx_Data[5], CAN1_0x1ff_Tx_Data[6], CAN1_0x1ff_Tx_Data[7]);
    Serial_Debug_Object.Printf("can1_200:%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\n",
                               CAN1_0x200_Tx_Data[0], CAN1_0x200_Tx_Data[1], CAN1_0x200_Tx_Data[2], CAN1_0x200_Tx_Data[3], CAN1_0x200_Tx_Data[4], CAN1_0x200_Tx_Data[5], CAN1_0x200_Tx_Data[6], CAN1_0x200_Tx_Data[7]);
    Serial_Debug_Object.Printf("can2_1ff:%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\n",
                               CAN2_0x1ff_Tx_Data[0], CAN2_0x1ff_Tx_Data[1], CAN2_0x1ff_Tx_Data[2], CAN2_0x1ff_Tx_Data[3], CAN2_0x1ff_Tx_Data[4], CAN2_0x1ff_Tx_Data[5], CAN2_0x1ff_Tx_Data[6], CAN2_0x1ff_Tx_Data[7]);
#endif
#if USER_TASK_DEBUG_SHOW_CAN1_RX
    Serial_Debug_Object.Printf("can1_rx:%.0f,%.0f,%.0f,%.0f,%.0f,0x%03X,%.0f,%.0f\n",
                               can1_rx_channels[0], can1_rx_channels[1], can1_rx_channels[2],
                               can1_rx_channels[3], can1_rx_channels[4],
                               (unsigned)User_Task_Get_CAN1_Rx_Last_StdId(),
                               can1_rx_channels[6], can1_rx_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_IMU
    Serial_Debug_Object.Printf("imu:%.3f,%.3f,%.3f,%.1f\n",
                               imu_channels[0], imu_channels[1], imu_channels[2], imu_channels[3]);
#endif
#if USER_TASK_DEBUG_SHOW_IMU_DIAG
    Serial_Debug_Object.Printf("imu_diag:%.3f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f\n",
                               imu_diag_channels[0], imu_diag_channels[1], imu_diag_channels[2], imu_diag_channels[3],
                               imu_diag_channels[4], imu_diag_channels[5], imu_diag_channels[6], imu_diag_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_IMU_EFFECT
    Serial_Debug_Object.Printf("imu_effect:%.0f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                               imu_effect_channels[0], imu_effect_channels[1], imu_effect_channels[2], imu_effect_channels[3],
                               imu_effect_channels[4], imu_effect_channels[5], imu_effect_channels[6], imu_effect_channels[7]);
#endif
#if USER_TASK_DEBUG_SHOW_STATE
    Serial_Debug_Object.Printf("state:%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
                               state_channels[0], state_channels[1], state_channels[2], state_channels[3], state_channels[4], state_channels[5]);
#endif
#if USER_TASK_DEBUG_SHOW_GIMBAL_PID
    Serial_Debug_Object.Printf("gimbal_pid:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f\n",
                               gimbal_pid_channels[0], gimbal_pid_channels[1], gimbal_pid_channels[2], gimbal_pid_channels[3],
                               gimbal_pid_channels[4], gimbal_pid_channels[5], gimbal_pid_channels[6], gimbal_pid_channels[7],
                               gimbal_pid_channels[8], gimbal_pid_channels[9], gimbal_pid_channels[10], gimbal_pid_channels[11],
                               gimbal_pid_channels[12], gimbal_pid_channels[13], gimbal_pid_channels[14], gimbal_pid_channels[15]);
#endif
#if USER_TASK_DEBUG_SHOW_GIMBAL_HOME
    Serial_Debug_Object.Printf("gimbal_home:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.0f,%.0f\n",
                               gimbal_home_channels[0], gimbal_home_channels[1], gimbal_home_channels[2], gimbal_home_channels[3],
                               gimbal_home_channels[4], gimbal_home_channels[5], gimbal_home_channels[6], gimbal_home_channels[7],
                               gimbal_home_channels[8], gimbal_home_channels[9], gimbal_home_channels[10], gimbal_home_channels[11]);
#endif
#endif
#endif // USER_TASK_DEBUG_PITCH_FEEDBACK_ONLY：专用流与旧分组互斥，避免VOFA通道串位。
}
#endif

static inline void User_Task_Zero_CAN1_0x200_Slot(uint8_t byte_offset)
{
    CAN1_0x200_Tx_Data[byte_offset] = 0;
    CAN1_0x200_Tx_Data[byte_offset + 1] = 0;
}

static inline void User_Task_Zero_CAN1_0x1FF_Slot(uint8_t byte_offset)
{
    CAN1_0x1ff_Tx_Data[byte_offset] = 0;
    CAN1_0x1ff_Tx_Data[byte_offset + 1] = 0;
}

static inline void User_Task_Zero_CAN2_0x1FF_Slot(uint8_t byte_offset)
{
    CAN2_0x1ff_Tx_Data[byte_offset] = 0;
    CAN2_0x1ff_Tx_Data[byte_offset + 1] = 0;
}

static inline void User_Task_Zero_CAN2_0x200_Slot(uint8_t byte_offset)
{
    CAN2_0x200_Tx_Data[byte_offset] = 0;
    CAN2_0x200_Tx_Data[byte_offset + 1] = 0;
}

/* [双YAW改进 2026-07-31]
 * 新增：小YAW失能时按实际配置清零对应总线的0x1FF槽位。
 * 修复：迁移到CAN1后若仍只清CAN2[0:1]，CAN1可能保留上一周期的小YAW电流命令。 */
static inline void User_Task_Zero_Small_Yaw_Output_Slot()
{
#if USER_TASK_SMALL_YAW_CAN_BUS == 1
    User_Task_Zero_CAN1_0x1FF_Slot(USER_TASK_0X1FF_SMALL_YAW_SLOT);
#else
    User_Task_Zero_CAN2_0x1FF_Slot(USER_TASK_0X1FF_SMALL_YAW_SLOT);
#endif
}

void User_Task_Apply_Motor_Switches()
{
#if !USER_TASK_ENABLE_MOTOR_OUTPUT
    std::memset(CAN1_0x200_Tx_Data, 0, 8);
    std::memset(CAN1_0x1ff_Tx_Data, 0, 8);
    std::memset(CAN2_0x1ff_Tx_Data, 0, 8);
#if USER_TASK_ENABLE_GIMBAL
    Robot.Gimbal.Yaw_Motor.Set_Target_Current(0.0f);
    Robot.Gimbal.Pitch_Motor.Set_Target_Current(0.0f);
    User_Task_Zero_CAN2_0x200_Slot(0);
    if (Robot.Pitch_Motor_Enabled)
    {
        Robot.Gimbal.Pitch_Motor.Disable();
        Robot.Pitch_Motor_Enabled = false;
    }
#endif
#if USER_TASK_ENABLE_BOOSTER
    Robot.Booster.Motor_Friction_Right.Set_Target_Current(0.0f);
    Robot.Booster.Motor_Friction_Left.Set_Target_Current(0.0f);
    Robot.Booster.Motor_Feeder.Set_Target_Current(0.0f);
    Robot.Booster.Target_Friction_Right = 0;
    Robot.Booster.Target_Friction_Left = 0;
    Robot.Booster.Target_Feeder = 0.0f;
#endif
    return;
#endif

#if USER_TASK_ENABLE_GIMBAL
#if !USER_TASK_ENABLE_MOTOR_YAW_6020
    Robot.Gimbal.Yaw_Motor.Set_Target_Current(0.0f);
    User_Task_Zero_Small_Yaw_Output_Slot();
#endif

#if !USER_TASK_ENABLE_MOTOR_PITCH_4310
    Robot.Gimbal.Pitch_Motor.Set_Target_Current(0.0f);
    User_Task_Zero_CAN2_0x200_Slot(0);
    if (Robot.Pitch_Motor_Enabled)
    {
        Robot.Gimbal.Pitch_Motor.Disable();
        Robot.Pitch_Motor_Enabled = false;
    }
#endif
#endif

#if USER_TASK_ENABLE_BOOSTER
#if !USER_TASK_ENABLE_MOTOR_FRICTION_RIGHT_3508
    Robot.Booster.Motor_Friction_Right.Set_Target_Current(0.0f);
    Robot.Booster.Target_Friction_Right = 0;
    User_Task_Zero_CAN1_0x1FF_Slot(USER_TASK_CAN1_0X1FF_FRICTION_RIGHT_SLOT); // 右摩擦轮ID8，对应0x1FF槽位
#endif

#if !USER_TASK_ENABLE_MOTOR_FRICTION_LEFT_3508
    Robot.Booster.Motor_Friction_Left.Set_Target_Current(0.0f);
    Robot.Booster.Target_Friction_Left = 0;
    User_Task_Zero_CAN1_0x1FF_Slot(USER_TASK_CAN1_0X1FF_FRICTION_LEFT_SLOT); // 左摩擦轮ID6，对应0x1FF槽位
#endif

#if !USER_TASK_ENABLE_MOTOR_FEEDER_2006
    Robot.Booster.Motor_Feeder.Set_Target_Current(0.0f);
    Robot.Booster.Target_Feeder = 0.0f;
    User_Task_Zero_CAN1_0x200_Slot(USER_TASK_CAN1_0X200_FEEDER_SLOT);     // 拨弹盘现为 ID1，对应 0x200[0:1]
    User_Task_Zero_CAN1_0x1FF_Slot(USER_TASK_CAN1_0X1FF_FEEDER_OLD_SLOT); // 清掉旧 ID7 槽位，防止残留
#endif
#endif
}

void Task_Init(void)
{
    CAN_Init(&hcan1, Can1_Callback);
    CAN_Init(&hcan2, Can2_Callback);

    Class_Robot::Init();

#if USER_TASK_ENABLE_GIMBAL && USER_TASK_ENABLE_MOTOR_OUTPUT && USER_TASK_ENABLE_MOTOR_PITCH_4310
    if (!Robot.Standby_Mode)
    {
        Robot.Gimbal.Pitch_Motor.Enable();
        Robot.Pitch_Motor_Enabled = true;
    }
    else
    {
        Robot.Pitch_Motor_Enabled = false;
    }
#else
    Robot.Pitch_Motor_Enabled = false;
#endif

#if USER_TASK_ENABLE_UART1_DEBUG
    // [Pitch反馈观测 2026-10-11] 专用只读流不注册串口调参命令，防止中断回包混入波形/抢占TX。
#if !USER_TASK_DEBUG_PITCH_FEEDBACK_ONLY
    Serial_Debug_Object.Init(&huart1);
    // [Small-YAW STA 2026-11-26] 正常闭环默认走 STA；PID 0/1 只影响限位回收和
    // YAW_USE_LINEAR_STA=false 的编译回退。STA 调参请改 Gimbal_Tune::YAW_STA_*。
    Serial_Debug_Object.Bind_PID(0, &Robot.Gimbal.PID_Yaw_Out);
    Serial_Debug_Object.Bind_PID(1, &Robot.Gimbal.PID_Yaw_In);
    // Pitch PID tuning commands must not silently edit inactive PID objects.
    if (!Gimbal_Tune::PITCH_USE_LINEAR_STA)
    {
        Serial_Debug_Object.Bind_PID(2, &Robot.Gimbal.Pitch_Motor.Get_Angle_PID());
        Serial_Debug_Object.Bind_PID(3, &Robot.Gimbal.Pitch_Motor.Get_Speed_PID());
    }
#endif
#if USER_TASK_ENABLE_VOFA_DEBUG
    Vofa_Debug_Object.Init(&huart6);
#endif
#endif

    TIM_Init(&htim3, Task1ms_TIM3_Callback);
    User_Task_Apply_Motor_Switches();
    init_finished = true;
    HAL_Delay(2000);
}

void Task_Loop(void)
{
    Class_Robot::Loop();
    User_Task_Apply_Motor_Switches();

#if USER_TASK_ENABLE_UART1_DEBUG
    static uint32_t tick_debug = 0;
    const uint32_t now = HAL_GetTick();
    if (now - tick_debug >= kUserTaskDebugPeriodMs)
    {
        tick_debug = now;
        User_Task_Debug_Output();
    }
#endif
}
