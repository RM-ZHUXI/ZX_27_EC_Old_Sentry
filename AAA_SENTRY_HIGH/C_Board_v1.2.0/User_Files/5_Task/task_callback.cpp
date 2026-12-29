/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Task_Callback.cpp
  * @brief          : 用户 CAN 回调分发与周期定时任务实现。
  * @author         : CHAOS
  * @date           : 2026/4/21
  * @version        : v1.1
  ******************************************************************************
  * @attention      :
  * 1. 板间通信主逻辑已迁移至 4_Interaction/ita_board_link.*。
  * 2. 本文件仅负责中断分发与 1ms 调度挂接。
  ******************************************************************************
  */
/* USER CODE END Header */

#include "task_callback.h"
#include "ita_robot.h"
#include "task_config.h"

/* [双YAW改进 2026-07-31]
 * 新增：把小YAW CAN1反馈诊断量设为具名全局变量，确保CLion可在任意断点直接监视变量名，
 * 不再要求调用getter函数或输入匿名命名空间限定名。 */
volatile uint32_t Can1_Rx_Small_Yaw_Count = 0;
volatile uint32_t Can1_Rx_Small_Yaw_Last_Tick = 0;

/* [Pitch发送链观测 2026-09-15] 不改CAN调度/频率，只检查原来被忽略的HAL返回值。
 * Accepted仅代表进了硬件邮箱，不代表总线上已应答；实机还需结合0x3FE抓包与hcan2.ErrorCode。 */
volatile uint32_t Pitch_Can_Tx_Accepted_Count = 0U;
volatile uint32_t Pitch_Can_Tx_Failed_Count = 0U;
volatile uint32_t Pitch_Can_First_Nonzero_Accepted_Tick = 0xFFFFFFFFU; // 系统ms，全F=尚未发生。
volatile uint8_t Pitch_Can_Last_Tx_Status = 0xFFU; // HAL状态，0=成功进入邮箱。

namespace
{
volatile uint32_t Can1_Rx_Total_Count = 0;
volatile uint32_t Can1_Rx_Feeder_Count = 0;
volatile uint32_t Can1_Rx_Friction_Left_Count = 0;
volatile uint32_t Can1_Rx_Friction_Right_Count = 0;
volatile uint32_t Can1_Rx_Board_Link_Count = 0;
volatile uint16_t Can1_Rx_Last_StdId = 0;
volatile uint8_t Can1_Rx_Last_DLC = 0;
volatile uint32_t Can1_Rx_Last_Tick = 0;
}

uint32_t User_Task_Get_CAN1_Rx_Total_Count(void) { return Can1_Rx_Total_Count; }
uint32_t User_Task_Get_CAN1_Rx_Feeder_Count(void) { return Can1_Rx_Feeder_Count; }
uint32_t User_Task_Get_CAN1_Rx_Friction_Left_Count(void) { return Can1_Rx_Friction_Left_Count; }
uint32_t User_Task_Get_CAN1_Rx_Friction_Right_Count(void) { return Can1_Rx_Friction_Right_Count; }
uint32_t User_Task_Get_CAN1_Rx_Board_Link_Count(void) { return Can1_Rx_Board_Link_Count; }
uint16_t User_Task_Get_CAN1_Rx_Last_StdId(void) { return Can1_Rx_Last_StdId; }
uint8_t User_Task_Get_CAN1_Rx_Last_DLC(void) { return Can1_Rx_Last_DLC; }
uint32_t User_Task_Get_CAN1_Rx_Last_Tick(void) { return Can1_Rx_Last_Tick; }

void Can1_Callback(Struct_CAN_Rx_Buffer *Can_RxMessage)
{
    ++Can1_Rx_Total_Count;
    Can1_Rx_Last_StdId = static_cast<uint16_t>(Can_RxMessage->Header.StdId);
    Can1_Rx_Last_DLC = static_cast<uint8_t>(Can_RxMessage->Header.DLC);
    Can1_Rx_Last_Tick = HAL_GetTick();

    switch (Can_RxMessage->Header.StdId)
    {
#if USER_TASK_ENABLE_DM_IMU && (USER_TASK_EXTERNAL_BIG_YAW_IMU_CAN_BUS == 1)
        /* [双YAW改进 2026-07-31]
         * 新增：在上板CAN1接收外置大YAW DM-IMU的0x11响应，并把真实DLC交给解析器。 */
        case DM_IMU_MSTID:
            Robot.DM_IMU.CAN_RxCpltCallback(Can_RxMessage->Header.StdId,
                                            Can_RxMessage->Data,
                                            Can_RxMessage->Header.DLC);
            break;
#endif

#if USER_TASK_SMALL_YAW_CAN_BUS == 1
        /* [双YAW改进 2026-07-31]
         * 新增：在上板CAN1分发小YAW 6020的0x205反馈；旧CAN2分发在当前配置下被删除。 */
        case USER_TASK_SMALL_YAW_FB_ID:
            ++Can1_Rx_Small_Yaw_Count;
            Can1_Rx_Small_Yaw_Last_Tick = HAL_GetTick();
            Robot.Gimbal.Yaw_Motor.CAN_RxCpltCallback(Can_RxMessage->Data);
            break;
#endif

        case USER_TASK_CAN1_FRICTION_RIGHT_FB_ID:
            ++Can1_Rx_Friction_Right_Count;
            Robot.Booster.Motor_Friction_Right.CAN_RxCpltCallback(Can_RxMessage->Data);
            if (Can_RxMessage->Header.DLC == 8U)
                Robot.Booster.On_Friction_Feedback(1U);
            break;

        case USER_TASK_CAN1_FRICTION_LEFT_FB_ID:
            ++Can1_Rx_Friction_Left_Count;
            Robot.Booster.Motor_Friction_Left.CAN_RxCpltCallback(Can_RxMessage->Data);
            if (Can_RxMessage->Header.DLC == 8U)
                Robot.Booster.On_Friction_Feedback(0U);
            break;

        case USER_TASK_CAN1_FEEDER_FB_ID:
            ++Can1_Rx_Feeder_Count;
            Robot.Booster.Motor_Feeder.CAN_RxCpltCallback(Can_RxMessage->Data);
            break;

        default:
            break;
    }
}

void Can2_Callback(Struct_CAN_Rx_Buffer *Can_RxMessage)
{
    switch (Can_RxMessage->Header.StdId)
    {
#if USER_TASK_ENABLE_DM_IMU && (USER_TASK_EXTERNAL_BIG_YAW_IMU_CAN_BUS == 2)
        /* [双YAW改进 2026-07-31]
         * 保留可回退配置：仅在显式选择CAN2时编译旧接收入口；当前CAN1配置会删除此逻辑。 */
        case DM_IMU_MSTID:
            Robot.DM_IMU.CAN_RxCpltCallback(Can_RxMessage->Header.StdId,
                                            Can_RxMessage->Data,
                                            Can_RxMessage->Header.DLC);
            break;
#endif

#if USER_TASK_SMALL_YAW_CAN_BUS == 2
        /* [双YAW改进 2026-07-31]
         * 保留显式回退：只有重新配置为CAN2时才编译小YAW旧接收入口。 */
        case USER_TASK_SMALL_YAW_FB_ID:
            Robot.Gimbal.Yaw_Motor.CAN_RxCpltCallback(Can_RxMessage->Data);
            break;
#endif

        case USER_TASK_CAN2_PITCH_FB_ID:
            // [Pitch反馈观测 2026-10-11] 传真实DLC，使短帧不能使用缓存残留字节生成电流反馈。
            Robot.Gimbal.Pitch_Motor.CAN_RxCpltCallback_CurrentLoop(Can_RxMessage->Data, Can_RxMessage->Header.DLC);
            break;

        /* [双YAW板间协议 2026-08-01]
         * 修复：板间链路物理上位于CAN2，0x311/0x315/0x316统一只在CAN2分发；
         * 删除旧CAN1板间入口，避免调试计数给出错误拓扑印象。 */
        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_REFEREE_BASE:
        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_STATE:
        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BULLET_SPEED:
        // [16路PID观测 2026-11-02] 下板大YAW实际控制快照从同一物理CAN2入口分发。
        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST: // [底盘观测 2026-12-26]
        case BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_PID:
            Robot.Board_Link.CAN_RxCpltCallback(Can_RxMessage);
            break;

        default:
            break;
    }
}

void Task1ms_TIM3_Callback()
{
    static int alive_mod100 = 0;
    static int alive_mod1000 = 0;
    static uint8_t board_link_phase_10ms = 0;
    /* [CAN2板间发送错峰 2026-10-09]
     * 新增：共用10ms相位计数，0x310在相位1、0x314在相位2提交；
     * 避开相位0/5的0x312与0x313，保留各帧原有周期，不在中断内等待邮箱。 */
    static constexpr uint8_t BOARD_LINK_CONTROL_TX_PHASE_10MS = 1U;
    static constexpr uint8_t BOARD_LINK_NAV_TX_PHASE_10MS = 2U;
    /* [双YAW反馈链 2026-08-01]
     * 新增：独立5ms分频，只调度外置大YAW IMU的0x312反馈帧。 */
    static uint8_t board_link_imu_mod5 = 0;
    static int pc_comm_mod10 = 0;

    ++alive_mod100;
    if (alive_mod100 >= 100)
    {
        alive_mod100 = 0;
        Class_Robot::TIM_100ms_Alive_PeriodElapsedCallback();
    }

    ++alive_mod1000;
    if (alive_mod1000 >= 1000)
    {
        alive_mod1000 = 0;
        Class_Robot::TIM_1000ms_Alive_PeriodElapsedCallback();
    }

    Robot.TIM_1ms_Calculate_Callback();
    User_Task_Apply_Motor_Switches();

    // DJI C610/C620: ID1~ID4 使用 0x200 控制帧，ID5~ID8 使用 0x1FF 控制帧。
    // 拨弹盘 2006 现在临时改为 ID1，因此必须周期发送 CAN1 0x200，
    // 否则 Motor_Feeder 写入 CAN1_0x200_Tx_Data 后不会真正发到电调。
    CAN_Send_Data(&hcan1, 0x200, CAN1_0x200_Tx_Data, 8);
    CAN_Send_Data(&hcan1, 0x1FF, CAN1_0x1ff_Tx_Data, 8);
#if USER_TASK_SMALL_YAW_CAN_BUS == 2
    /* [双YAW改进 2026-07-31]
     * 删除：小YAW迁到CAN1后，不再无条件发送旧CAN2 0x1FF空帧。
     * 保留：只有显式把小YAW配置回CAN2时，才恢复该控制帧发送。 */
    CAN_Send_Data(&hcan2, 0x1FF, CAN2_0x1ff_Tx_Data, 8);
#endif
    // [2026-09-15] 记录经电机总开关处理后真正提交的Pitch帧，区分有指令但邮箱拒收的情况。
    Pitch_Can_Last_Tx_Status = CAN_Send_Data(&hcan2, 0x3FE, CAN2_0x3fe_Tx_Data, 8);
    if (Pitch_Can_Last_Tx_Status == HAL_OK)
    {
        ++Pitch_Can_Tx_Accepted_Count;
        if ((CAN2_0x3fe_Tx_Data[0] != 0U || CAN2_0x3fe_Tx_Data[1] != 0U) &&
            Pitch_Can_First_Nonzero_Accepted_Tick == 0xFFFFFFFFU)
            Pitch_Can_First_Nonzero_Accepted_Tick = HAL_GetTick();
    }
    else ++Pitch_Can_Tx_Failed_Count;

    board_link_phase_10ms++;
    if (board_link_phase_10ms >= 10U)
    {
        board_link_phase_10ms = 0U;
    }

    /* [双YAW大YAW低速闭环调度 2026-08-02]
     * 修改：0x312反馈与0x313安全仲裁命令保持同一5ms节拍；mode由分配器握手状态决定。 */

    // [2026-10-09] 删除独立mod10分频：0x310仍为10ms一次，改在相位1提交，避免与5ms报文集中抢邮箱。
    if (board_link_phase_10ms == BOARD_LINK_CONTROL_TX_PHASE_10MS)
    {
        Robot.Board_Link.TIM_1ms_Send_Control_PeriodElapsedCallback();
    }

    /* [双YAW板间闭环调度 2026-08-02]
     * 修改：5ms周期先发送零点后的0x312反馈，再发送0x313实际命令；下板按epoch/seq和安全门接入大YAW。 */
    if (++board_link_imu_mod5 >= 5U)
    {
        board_link_imu_mod5 = 0U;
        Robot.Board_Link.TIM_5ms_Send_Gimbal_IMU_PeriodElapsedCallback();
        Robot.TIM_5ms_Big_Yaw_Command_Send_Callback();
    }

    /* [NUC导航发送错峰 2026-10-09]
     * 修改：0x314从相位0移至相位2，周期仍为10ms；避免排在0x310/0x312/0x313之后被满邮箱拒收。
     * 错峰不保证总线拥塞时必然发送成功，提交结果由Tx_Nav_Accepted/Failed_Count监测。 */
    if (board_link_phase_10ms == BOARD_LINK_NAV_TX_PHASE_10MS)
    {
        Robot.Board_Link.TIM_10ms_Send_PeriodElapsedCallback();
    }

    // Measurement frame uses phase 4; existing control/IMU/NAV schedules stay intact.
    if (board_link_phase_10ms == 4U) Robot.Board_Link.TIM_10ms_Send_Accel();

    /* USB/USART1 PC 通信发送任务：由 1ms 调度分频到 10ms。 */
    ++pc_comm_mod10;
    if (pc_comm_mod10 >= 10)
    {
        pc_comm_mod10 = 0;
        Robot.TIM_10ms_PC_Communication_Callback();
    }
}
