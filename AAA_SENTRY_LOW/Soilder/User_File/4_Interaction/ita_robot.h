#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

#include "1_Middleware/1_Driver/TIM/drv_tim.h"
#include "1_Middleware/3_Debug/debug_cmd_interface.h"
#include "1_Middleware/3_Debug/debug_log.h"

#include "2_Device/DR16/dvc_dr16.h"
#include "2_Device/Motor/Motor_DJI/dvc_motor_dji.h"
#include "3_Chariot/1_Module/Chassis/crt_chassis.h"
#include "2_Device/Referee/dvc_referee.h"
#include "3_Chariot/1_Module/Nav/naivgation.h"

/* [0x310控制链安全监测 2026-08-02]
 * 新增：下板直接观察上板整机状态、帧龄和合法性；超过50ms或状态非法时大YAW必须保持Exit。 */
extern volatile uint8_t BoardLink_Control_Robot_Status;          // 最近有效0x310.byte0：0=待机，1=遥控，2=键鼠/特殊模式。
extern volatile uint32_t BoardLink_Control_Rx_Count;             // 累计收到DLC正确的0x310帧数。
extern volatile uint32_t BoardLink_Control_Last_Rx_Tick;        // 最近收到DLC正确0x310的HAL毫秒Tick。
extern volatile uint32_t BoardLink_Control_Age_Ms;              // 0x310帧龄，单位ms；超过50ms判定控制链离线。
extern volatile uint32_t BoardLink_Control_Invalid_Dlc_Count;   // 0x310长度错误累计次数。
extern volatile uint32_t BoardLink_Control_Invalid_Status_Count; // 0x310.robot_status不在0~2的累计次数。
extern volatile bool BoardLink_Control_Last_Frame_Valid;        // 最近DLC正确帧的robot_status是否也合法。
extern volatile bool BoardLink_Control_Online;                  // 帧龄<=50ms且最近状态合法；大YAW运行时安全前提。
/* [S1上档逆时针自转 2026-09-13]
 * 修改：公开0x310.byte3模式与非法计数，替代旧Reserved_Right_X监测项。 */
extern volatile uint8_t BoardLink_Control_Chassis_Mode;         // 0=手动,1=UP逆时针自转,2=DOWN导航。
extern volatile uint32_t BoardLink_Control_Invalid_Mode_Count; // 非0/1/2的模式累计数。

/* [NUC导航0x314监测 2026-09-07]
 * 新增：下板可直接观察导航帧、模式仲裁和最终选中速度；无需在CLion实时监测里调用函数。 */
extern volatile uint32_t BoardLink_Nav_Rx_Count;                 // DLC正确的0x314累计接收数。
extern volatile uint32_t BoardLink_Nav_Last_Rx_Tick;             // 最近语义合法0x314的HAL毫秒Tick。
extern volatile uint32_t BoardLink_Nav_Age_Ms;                   // 最近语义合法0x314帧龄，单位ms。
extern volatile uint32_t BoardLink_Nav_Invalid_Dlc_Count;        // 0x314长度错误累计数。
extern volatile uint32_t BoardLink_Nav_Invalid_Value_Count;      // 坐标标志或速度范围错误累计数。
extern volatile uint32_t BoardLink_Nav_Seq_Drop_Count;           // 0x314序号不连续累计数。
extern volatile bool BoardLink_Nav_Last_Frame_Valid;             // 最近候选0x314是否通过语义检查。
extern volatile bool BoardLink_Nav_Link_Online;                  // 0x314帧本身是否在100ms超时内持续到达。
extern volatile bool BoardLink_Nav_Source_Online;                // 上板声明NUC USB数据是否新鲜。
extern volatile bool BoardLink_Nav_Control_Request;              // 上板声明操作者是否切到导航档。
extern volatile bool BoardLink_Nav_Control_Active;               // 本周期NUC速度是否真正取得底盘控制权。
extern volatile uint8_t BoardLink_Nav_Status;                    // 最近合法0x314状态位。
extern volatile uint8_t BoardLink_Nav_Seq;                       // 最近合法0x314序号。
extern volatile float BoardLink_Nav_Target_Forward_Mps;          // NUC大YAW前向目标，m/s。
extern volatile float BoardLink_Nav_Target_Left_Mps;             // NUC大YAW左向目标，m/s。
extern volatile float BoardLink_Nav_Target_Wz_Rad_S;             // NUC底盘逆时针角速度，rad/s。
extern volatile float BoardLink_RC_Target_Forward_Mps;           // 0x310摇杆换算的大YAW前向目标，m/s。
extern volatile float BoardLink_RC_Target_Left_Mps;              // 0x310摇杆换算的大YAW左向目标，m/s。
// [2026-09-13] 新增当前有效RC角速度；UP为正配置值，失联/其他模式为0，单位rad/s。
extern volatile float BoardLink_RC_Target_Wz_Rad_S;
extern volatile uint8_t BoardLink_Chassis_Command_Source;        // [2026-09-13] 0=停车,1=遥控,2=NUC,3=导航等待,4=UP自转。
extern volatile float BoardLink_Chassis_Selected_Forward_Mps;    // 仲裁后送入坐标变换的前向速度，m/s。
extern volatile float BoardLink_Chassis_Selected_Left_Mps;       // 仲裁后送入坐标变换的左向速度，m/s。
extern volatile float BoardLink_Chassis_Selected_Wz_Rad_S;       // 仲裁后底盘逆时针角速度，rad/s。

/* [大YAW相对底盘坐标监测 2026-09-07]
 * 新增：世界IMU继续服务大YAW闭环；底盘坐标旋转改用直接表示“大YAW平台相对底盘”的4310关节编码器。 */
extern volatile float BoardLink_Big_Yaw_Motor_Raw_Angle_Rad;     // 4310原始连续角，rad。
extern volatile float BoardLink_Big_Yaw_Motor_Raw_Rate_Rad_S;    // 4310原始角速度，rad/s。
extern volatile float BoardLink_Big_Yaw_Relative_Angle_Rad;      // 大YAW相对底盘夹角，逆时针为正且包到[-pi,pi]。
extern volatile float BoardLink_Big_Yaw_Relative_Rate_Rad_S;     // 大YAW相对底盘角速度，逆时针为正，rad/s。
extern volatile bool BoardLink_Big_Yaw_Relative_Feedback_Valid;  // 0x31反馈在线且数值有限。

/* [大YAW正式反馈链 2026-08-02]
 * 修改：下板CLion可直接监测的0x312接收量；通过epoch与稳定帧检查后作为正式世界角反馈。 */
extern volatile uint32_t BoardLink_Big_Yaw_Imu_Rx_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Imu_Last_Rx_Tick;
extern volatile uint32_t BoardLink_Big_Yaw_Imu_Age_Ms;
extern volatile uint32_t BoardLink_Big_Yaw_Imu_Seq_Drop_Count;
extern volatile int32_t BoardLink_Big_Yaw_Total_Mdeg;
extern volatile int16_t BoardLink_Big_Yaw_Rate_Dps10;
extern volatile float BoardLink_Big_Yaw_World_Deg;
extern volatile float BoardLink_Big_Yaw_Rate_Dps;
extern volatile uint8_t BoardLink_Big_Yaw_Imu_Status;
extern volatile uint8_t BoardLink_Big_Yaw_Imu_Seq;
extern volatile bool BoardLink_Big_Yaw_Imu_Online;
/* [大YAW启动世界零点监测 2026-08-02]
 * 新增：直接观察0x312的坐标epoch、零点有效性和稳定帧计数；epoch改变会先失能再重新握手。 */
extern volatile uint8_t BoardLink_Big_Yaw_Coordinate_Epoch;
extern volatile bool BoardLink_Big_Yaw_Startup_Zero_Valid;
extern volatile uint32_t BoardLink_Big_Yaw_Coordinate_Stable_Frame_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Coordinate_Reset_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Imu_Jump_Reject_Count;

/* [大YAW正式命令链 2026-08-02]
 * 修改：0x313统一BigYawCommand直接监测量；通过安全检查和状态机握手后接入大YAW PID。 */
extern volatile uint32_t BoardLink_Big_Yaw_Command_Rx_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Command_Last_Rx_Tick;
extern volatile uint32_t BoardLink_Big_Yaw_Command_Age_Ms;
extern volatile uint32_t BoardLink_Big_Yaw_Command_Seq_Drop_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Command_Invalid_Count;
extern volatile int32_t BoardLink_Big_Yaw_Command_Target_Mdeg;
extern volatile int16_t BoardLink_Big_Yaw_Command_Rate_Dps10;
extern volatile float BoardLink_Big_Yaw_Command_Target_Deg;
extern volatile float BoardLink_Big_Yaw_Command_Rate_Dps;
extern volatile uint8_t BoardLink_Big_Yaw_Command_Mode;
extern volatile uint8_t BoardLink_Big_Yaw_Command_Seq;
extern volatile bool BoardLink_Big_Yaw_Command_Last_Frame_Valid;
extern volatile bool BoardLink_Big_Yaw_Command_Online;
extern volatile uint8_t BoardLink_Big_Yaw_Command_Ack_Seq;
extern volatile uint32_t BoardLink_Big_Yaw_Command_Stable_Frame_Count;

/* [大YAW闭环状态回传 2026-08-02]
 * 修改：0x315回传真实大YAW控制状态、命令ACK和电机反馈在线量。 */
extern volatile uint32_t BoardLink_Big_Yaw_State_Tx_Count;
extern volatile uint32_t BoardLink_Big_Yaw_State_Last_Tx_Tick;
extern volatile int32_t BoardLink_Big_Yaw_State_Actual_Mdeg;
extern volatile int16_t BoardLink_Big_Yaw_State_Rate_Dps10;
extern volatile uint8_t BoardLink_Big_Yaw_State_Status;
extern volatile uint8_t BoardLink_Big_Yaw_State_Seq;
extern volatile uint32_t BoardLink_Big_Yaw_Motor_Feedback_Rx_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Motor_Feedback_Last_Rx_Tick;
extern volatile uint32_t BoardLink_Big_Yaw_Motor_Feedback_Age_Ms;
extern volatile bool BoardLink_Big_Yaw_Motor_Feedback_Online;
/* [大YAW电机状态直接观测 2026-08-02]
 * 新增：公开4310底层控制状态枚举值，供CLion直接监测，避免调试器调用getter影响实时性。 */
extern volatile uint8_t BoardLink_Big_Yaw_Motor_Control_Status;
extern volatile bool BoardLink_Big_Yaw_Control_Armed; // 简化调试版：0x31在线且电机报告ENABLE。

/* [大YAW低速闭环直接监测量 2026-08-02]
 * 新增：所有量均为CLion可直接添加的变量，不需要调用getter。 */
extern volatile uint8_t BoardLink_Big_Yaw_Control_State;        // 调试简化状态：0=STOPPED，1=ENABLING，2=ACTIVE。
extern volatile uint8_t BoardLink_Big_Yaw_Control_Block_Reason; // 当前未输出原因，数值定义见ita_robot.cpp枚举中文注释。
extern volatile uint32_t BoardLink_Big_Yaw_Control_Block_Transition_Count; // 阻断原因真正发生变化的累计次数，不是调试器刷新次数。
extern volatile uint8_t BoardLink_Big_Yaw_Control_Fault_Code;   // 锁存故障码；待机后才允许清除并重试。
extern volatile bool BoardLink_Big_Yaw_Control_Output_Allowed;  // 所有运行时门满足且电机已使能。
extern volatile bool BoardLink_Big_Yaw_Control_Output_Active;   // ARMED状态正在计算并发送速度闭环。
extern volatile float BoardLink_Big_Yaw_Control_Target_Deg;     // PID采用的大YAW世界连续目标，单位deg。
extern volatile float BoardLink_Big_Yaw_Control_Feedback_Deg;   // PID采用的大YAW世界连续反馈，单位deg。
extern volatile float BoardLink_Big_Yaw_Control_Error_Deg;      // 目标减反馈，单位deg。
extern volatile float BoardLink_Big_Yaw_Control_World_Omega_Rad_S; // 世界正方向速度命令，单位rad/s，尚未乘电机方向。
extern volatile float BoardLink_Big_Yaw_Control_Motor_Omega_Rad_S; // 最终发送给4310的速度，单位rad/s，已乘输出方向。
// [自转补偿监测 2026-09-15] 原始/滤波底盘世界转速(rad/s)、数据资格及最终电机限幅。
extern volatile float BoardLink_Big_Yaw_Chassis_Rate_Raw_Rad_S;
extern volatile float BoardLink_Big_Yaw_Chassis_Rate_Rad_S;
extern volatile bool BoardLink_Big_Yaw_Chassis_Rate_Valid;
extern volatile int32_t BoardLink_Big_Yaw_Rate_Pair_Skew_Ms;
extern volatile bool BoardLink_Big_Yaw_Motor_Rate_Saturated;
extern volatile uint32_t BoardLink_Big_Yaw_Control_Zero_Hold_Age_Ms; // 简化调试版不再使用，应保持0。
extern volatile uint32_t BoardLink_Big_Yaw_Control_Enter_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Control_Arm_Count;
/* [大YAW Enter握手直接监测量 2026-08-03]
 * 新增：均可直接加入CLion实时监测，不需要调用getter。 */
extern volatile bool BoardLink_Big_Yaw_Control_Prearm_Ready; // true=除0x31外的Enter前置安全门全部满足。
extern volatile uint32_t BoardLink_Big_Yaw_Control_Enter_Wait_Age_Ms; // 已发送Enter后等待0x31/ENABLE的时间，单位ms。
extern volatile uint32_t BoardLink_Big_Yaw_Control_Enter_Timeout_Count; // 简化调试版取消超时锁存，应保持0。
extern volatile uint32_t BoardLink_Big_Yaw_Control_Disarm_Count;
extern volatile uint32_t BoardLink_Big_Yaw_Control_Direction_Mismatch_Ms; // 命令方向与IMU角速度反向的连续毫秒数。
extern volatile uint32_t BoardLink_Big_Yaw_Control_Last_Exit_Tick; // 最近一次向大YAW 4310发送Exit的HAL毫秒Tick。
extern volatile uint32_t BoardLink_Big_Yaw_Control_Unexpected_Enable_Exit_Count; // 阻断态发现电机仍ENABLE而补发Exit的累计次数。


class Robot{

public:
    static Chassis chassis;
    static Class_DR16 dr16;
    static Class_Referee referee;
    static NavigationHandler navigation;

    static void init();
    static void loop();
private:

    static void TIM_1ms_Calculate_PeriodElapsedCallback();
    static void TIM_100ms_PeriodElapsedCallback();
	static void TIM_500us_PeriodElapsedCallback();

    static void Device_CAN1_Callback(Struct_CAN_Rx_Buffer* CAN_RxMessage);
    static void Device_CAN2_Callback(Struct_CAN_Rx_Buffer* CAN_RxMessage);
    static void Debug_USART1_Callback(uint8_t* Rx_Data, uint16_t Length);
    static void DR16_UART3_Callback(uint8_t* Rx_Data, uint16_t Length);
    static void Referee_USART2_Callback(uint8_t* Rx_Data, uint16_t Length);

    static void IMU_SPI1_Callback(uint16_t Length);
    static void IST_I2C3_Callback(uint16_t DevAddress, uint8_t *Tx_Buffer, uint8_t *Rx_Buffer, uint16_t Tx_Length, uint16_t Rx_Length);
    static void IST_I2C3_Error_Callback(uint16_t DevAddress);

    static void Controlcmd_DataProcess(uint8_t* Rx_Data, uint16_t Length);

};

#endif
