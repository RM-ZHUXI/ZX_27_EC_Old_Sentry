/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : ita_board_link.h
  * @brief          : CAN2 板间通信协议与上板链路管理类定义。
  * @author         : CHAOS
  * @date           : 2026/4/24
  * @version        : v1.2
  ******************************************************************************
  * @attention      :
  * 1. 本文件统一收口 C_Board_v1.2 的板间通信，实际 CAN 句柄在 ita_robot.cpp 传入 hcan2。
  * 2. 上板 -> 下板：0x310 合并 8 字节帧。
  *    byte0 robot_status：0=待机，1=遥控器模式，2=键鼠/预留模式。
  *    byte1 left_x：左摇杆横向，-100~100，0 为中位。
  *    byte2 left_y：左摇杆纵向，-100~100，0 为中位。
  *    byte3 chassis_mode：2026-09-13改为0手动/1逆时针自转/2导航/3底盘跟随，必须与下板同步更新。
  *    byte4~5 small_yaw_relative_angle_cdeg：小YAW相对大YAW机械角，单位0.01deg，左正。
  *    byte6~7 small_yaw_relative_rate_mradps：同源相对角速度，单位0.001rad/s，左正。
 *    0x312独立发送外置大YAW平台DM IMU启动零点连续角与角速度；0x313现已由安全握手和双YAW分配器生成正式命令。
  * 3. [双YAW板间协议 2026-08-01] 下板 -> 上板：
  *    0x311固定为6字节裁判基础数据，0x315固定为大YAW状态，0x316固定为弹速。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef ITA_BOARD_LINK_H
#define ITA_BOARD_LINK_H

#include "drv_can.h"
#include <cstdint>

class Class_Remote_VT13;
class Class_DR16;
class Class_Referee;
class Class_Board_IMU;
class Class_DM_IMU;
class Class_NUC_Navigation;
class Class_Gimbal;

/* ---------------- 上板 -> 下板：控制帧 ---------------- */
#define BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_CONTROL     0x310U
#define BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_GIMBAL_IMU  0x312U
#define BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_BIG_YAW_COMMAND 0x313U
#define BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_NAV         0x314U
// 0x318: unmodified DM acceleration packet [01,temp,axLE16,ayLE16,azLE16]. Telemetry only.
#define BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_ACCEL       0x318U

/* ---------------- 下板 -> 上板：状态与裁判数据 ---------------- */
#define BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_REFEREE_BASE 0x311U
/* [双YAW板间协议 2026-08-01]
 * 新增：0x315专用于下板回传大YAW实际状态，不与裁判或弹速复用。 */
#define BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_STATE 0x315U
/* [双YAW反馈链 2026-08-01]
 * 修改：下板原0x312弹速回传迁移到0x316，给上板->下板大YAW IMU反馈让出唯一语义。 */
#define BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BULLET_SPEED 0x316U
/* [16路PID观测 2026-11-02] 0x317仅回传下板控制快照；四个带序号的片段组成一组，不参与控制与ACK。 */
#define BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_PID 0x317U
// [底盘观测 2026-12-26] 独立回传车体控制目标/轮速反解反馈。
#define BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST 0x319U

/* [S1上档逆时针自转 2026-09-13]
 * 新增：0x310.byte3传递底盘模式而非右摇杆或滚轮；模式与整机状态同帧发布，
 * 防止从DOWN切回UP/MIDDLE时，尚未更新的0x314导航请求抢占底盘。上下板枚举值必须一致。 */
enum Enum_BoardLink_Chassis_Mode : uint8_t
{
    BoardLink_Chassis_Mode_MANUAL = 0U,   // S1 MIDDLE：左摇杆平移，角速度为0。
    BoardLink_Chassis_Mode_SPIN_CCW = 1U, // S1 UP：左摇杆平移叠加下板配置的逆时针角速度。
    BoardLink_Chassis_Mode_NAVIGATION = 2U, // S1 DOWN：等待并采用合法NUC速度。
    BoardLink_Chassis_Mode_CHASSIS_FOLLOW = 3U, // S1中档可选，转速见0x313模式4。
};

#pragma pack(push, 1)

/*
 * 上板 -> 下板 0x310 合并控制帧，严格对应 Buffer[0]~Buffer[7]。
 *
 * 该帧把“DR16底盘控制量”和“小YAW相对大YAW机械反馈”合并发送，多字节字段为小端。
 * [S1上档逆时针自转 2026-09-13]
 * byte3改为chassis_mode；跟随模式右摇杆横向转速走0x313，滚轮仍用于拨弹。
 * 下板按robot_status + chassis_mode + CH2/CH3选择底盘目标；小YAW反馈用于枪口到车体的坐标旋转。
 * 该帧现在由10ms周期发送；大YAW平台世界反馈改由独立0x312以5ms周期发送。
 *
 * byte0 robot_status:
 *   0=启动/失联等安全失能, 1=遥控运行, 2=键鼠/预留；S1三个正常档位均不再请求整车待机
 * byte1~2 left_x/left_y:
 *   有符号归一化定点值 -100~100；下板解码 norm=i8/100.0f
 * byte3 chassis_mode:
 *   0=手动平移, 1=逆时针自转并允许平移, 2=导航, 3=底盘跟随；不是归一化角速度，旧下板不可混用
 * byte4~5 small_yaw_relative_angle_cdeg:
 *   GM6020编码器扣除固定机械中位后的相对角，int16，0.01deg，左正右负。
 * byte6~7 small_yaw_relative_rate_mradps:
 *   GM6020相对角速度，int16，0.001rad/s，左正右负。
 *
 * [0x310小YAW反馈 2026-11-06]
 * 后四字节替换旧IMU兼容字段，上下板必须配套更新。
 * 直接发送机械反馈，不附加IMU就绪、独立在线或超时门控。
 */
struct Struct_BoardLink_Master_To_Slave_Control
{
    uint8_t robot_status;
    int8_t left_x;
    int8_t left_y;
    uint8_t chassis_mode; // [2026-09-13] Enum_BoardLink_Chassis_Mode；运行时请求由Robot唯一仲裁。
    int16_t small_yaw_relative_angle_cdeg;
    int16_t small_yaw_relative_rate_mradps;
};

/*
 * [双YAW反馈链 2026-08-01]
 * 0x312固定为“外置大YAW平台IMU反馈”，只允许上板发送、下板接收。
 * 它不再使用随枪口运动的板载BMI088，避免把枪口坐标误当作大YAW平台坐标。
 */
struct Struct_BoardLink_Master_To_Slave_Gimbal_IMU
{
    int32_t yaw_total_mdeg;   // 大YAW平台世界连续yaw，单位0.001deg
    int16_t yaw_rate_dps10;   // 同一外置IMU连续yaw差分角速度，单位0.1deg/s
    /* [大YAW启动世界零点协议 2026-08-02]
     * 修改：bit3声明启动零点有效，bit7:4携带坐标epoch；下板不得把不同epoch的目标和反馈混用。 */
    uint8_t status;           // bit0=IMU在线, bit1=连续角有效, bit2=角速度有效, bit3=启动零点有效, bit7:4=epoch
    uint8_t seq;              // 递增序号
};

/*
 * [双YAW板间协议 2026-08-01]
 * 修改：0x313从“仅自瞄YAW”统一为BigYawCommand，手动/自瞄以后都只能通过同一枪口世界目标生成它。
 * [大YAW正式输出接通 2026-08-02]
 * 修改：mode由运行时安全状态机生成；未握手时发送DISABLED/HOLD，完成下板ACK与armed确认后才允许FOLLOW。
 */
enum Enum_BoardLink_Big_Yaw_Command_Mode : uint8_t
{
    BoardLink_Big_Yaw_Command_Mode_DISABLED = 0U,
    BoardLink_Big_Yaw_Command_Mode_HOLD = 1U,
    BoardLink_Big_Yaw_Command_Mode_FOLLOW = 2U,
    BoardLink_Big_Yaw_Command_Mode_CRUISE = 3U, // 大YAW相对底盘=-0.5*底盘执行指令速度。
    BoardLink_Big_Yaw_Command_Mode_RELATIVE_HOLD = 4U, // 速度字段为底盘转速，0.1deg/s，世界角仅作同步。
};

struct Struct_BoardLink_Master_To_Slave_Big_Yaw_Command
{
    int32_t yaw_target_mdeg;  // 大YAW世界连续目标，单位0.001deg
    int16_t yaw_rate_dps10;   // 大YAW目标角速度前馈，单位0.1deg/s
    uint8_t mode;             // 0=失能/仅验链, 1=保持, 2=双YAW跟随, 3=相对半速巡航（角/速度字段不用于控制）
    uint8_t seq;              // 递增序号
};

/* 0x314 保持原有 8 字节布局。V2 导航平移以大 YAW 为参考，不含小 YAW。 */
enum Enum_BoardLink_Nav_Status : uint8_t
{
    BoardLink_Nav_Status_SOURCE_ONLINE = 0x01U,   // 上板最近100ms收到合法NUC USB帧。
    BoardLink_Nav_Status_CONTROL_REQUEST = 0x02U, // 操作者处于导航请求档（当前为DR16左拨杆DOWN）。
    BoardLink_Nav_Status_BIG_YAW_FRAME = 0x04U,   // 导航参考系为大 YAW；遥控仍使用枪口。
};

struct Struct_BoardLink_Master_To_Slave_Nav
{
    int16_t vx_mmps;           // 大 YAW 前向速度，按原有内部符号适配，mm/s。
    int16_t vy_mmps;           // 大 YAW 左向速度，按原有内部符号适配，mm/s。
    int16_t vz_mradps;         // 底盘自转速度 mrad/s，V2 导航固定为零。
    uint8_t status;            // Enum_BoardLink_Nav_Status按位组合。
    uint8_t seq;               // 上板每发送一帧递增，用于下板诊断丢帧/重启。
};

/* [双YAW板间协议 2026-08-01]
 * 修复：0x311按正式下板真实发送的6字节裁判基础数据解析，删除旧8字节热量结构的错误语义。 */
struct Struct_BoardLink_Slave_To_Master_Referee_Base
{
    uint8_t stage_enum;
    uint16_t stage_remain_time;
    uint16_t current_hp;
    uint8_t middle_buff_status;
};

/* [大YAW闭环握手协议 2026-08-02]
 * 修改：0x315回传下板真实采用的反馈和安全状态；seq不再自增，而是确认最近接受的0x313命令序号。 */
struct Struct_BoardLink_Slave_To_Master_Big_Yaw_State
{
    int32_t yaw_actual_mdeg;  // 下板实际采用的大YAW连续反馈，单位0.001deg
    int16_t yaw_rate_dps10;   // 下板实际采用的大YAW角速度，单位0.1deg/s
    uint8_t status;           // bit0=IMU在线, bit1=命令在线, bit2=电机反馈在线, bit3=armed, bit4=输出允许, bit5=待机, bit6=控制故障
    uint8_t seq;              // 下板最近接受的0x313命令seq，用作命令确认ACK
};

struct Struct_BoardLink_Slave_To_Master_Bullet_Speed
{
    float bullet_speed_mps;
};

/* [16路PID观测 2026-11-02] 与下板保持一致：index=0目标角deg、1反馈角deg、2世界目标速度dps、3世界反馈速度dps。
 * 四片使用同一采样序号；valid=1表示该快照IMU在线且四个数值有限。保留float，避免连续世界角被int16截断。 */
struct Struct_BoardLink_Slave_To_Master_Big_Yaw_PID
{
    float value;
    uint16_t sample_seq;
    uint8_t index;
    uint8_t valid;
};

// [底盘观测 2026-12-26] 0x319只读分片：0/1=Vx目标/反馈m/s，2/3=Vy，4/5=Wz目标/反馈rad/s。
// 同组序号相同；valid=1要求四轮反馈有效且六项有限，不参与任何控制或ACK。
struct Struct_BoardLink_Slave_To_Master_Chassis_Twist
{
    float value;
    uint16_t sample_seq;
    uint8_t index;
    uint8_t valid;
};

#pragma pack(pop)

static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Control) == 8U, "Master-to-slave control frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Gimbal_IMU) == 8U, "Gimbal IMU frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Big_Yaw_Command) == 8U, "BigYawCommand frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Nav) == 8U, "Nav frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Referee_Base) == 6U, "Referee base frame must be 6 bytes");
static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Big_Yaw_State) == 8U, "BigYawState frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Bullet_Speed) == 4U, "Bullet speed frame must be 4 bytes");
static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Big_Yaw_PID) == 8U, "BigYaw PID fragment must be 8 bytes");

static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Chassis_Twist) == 8U, "Chassis twist fragment must be 8 bytes");

struct Struct_BoardLink_Debug_Info
{
    Struct_BoardLink_Master_To_Slave_Control Tx_Control = {};
    Struct_BoardLink_Master_To_Slave_Gimbal_IMU Tx_Gimbal_IMU = {};
    /* [双YAW板间监测量中文说明 2026-08-02]
     * 修改：标明0x313/0x315调试量的方向、单位和诊断用途；不改变报文内容。 */
    Struct_BoardLink_Master_To_Slave_Big_Yaw_Command Tx_Big_Yaw_Command = {}; // 最近一次上板发送的0x313目标/前馈/mode/seq。
    Struct_BoardLink_Master_To_Slave_Nav Tx_Nav = {}; // 最近一次0x314导航定点速度、状态和序号。
    Struct_BoardLink_Slave_To_Master_Referee_Base Rx_Referee_Base = {};
    Struct_BoardLink_Slave_To_Master_Big_Yaw_State Rx_Big_Yaw_State = {}; // 最近一次下板回传的0x315角度/角速度/状态/seq。
    Struct_BoardLink_Slave_To_Master_Bullet_Speed Rx_Bullet_Speed = {};

    /* [16路PID观测 2026-11-02] 只在同序号四片全部到齐后一次性发布；串口超过100ms未收到完整组时显示NaN。 */
    float Big_Yaw_PID_Target_Deg = 0.0f;
    float Big_Yaw_PID_Feedback_Deg = 0.0f;
    float Big_Yaw_PID_Target_Dps = 0.0f;
    float Big_Yaw_PID_Feedback_Dps = 0.0f;
    uint32_t Rx_Big_Yaw_PID_Count = 0U;
    uint32_t Last_Rx_Big_Yaw_PID_Tick = 0U;
    bool Big_Yaw_PID_Valid = false;
    // [底盘观测 2026-12-26] 六片完整到齐后一次性发布，超过100ms串口输出NaN。
    float Chassis_Twist_Values[6] = {};
    uint32_t Last_Rx_Chassis_Twist_Tick = 0U;
    uint32_t Rx_Chassis_Twist_Count = 0U;
    bool Chassis_Twist_Valid = false;

    uint32_t Tx_Control_Count = 0U;
    uint32_t Tx_Gimbal_IMU_Count = 0U;
    uint32_t Tx_Big_Yaw_Command_Count = 0U; // 0x313累计发送帧数；正常时约每5ms增加1。
    // [导航CAN提交结果 2026-10-09] 保留旧计数的尝试语义，新增HAL提交结果；Accepted不等于下板已收到。
    uint32_t Tx_Nav_Count = 0U;                     // 0x314调用CAN发送的累计尝试次数，包含失败。
    volatile uint32_t Tx_Nav_Accepted_Count = 0U;   // HAL_OK：成功进入硬件邮箱的累计次数。
    volatile uint32_t Tx_Nav_Failed_Count = 0U;     // HAL返回非OK的累计次数，包括邮箱满等原因。
    volatile uint8_t Tx_Nav_Last_Status = 0xFFU;    // 最近一次HAL返回值：0=OK，非0=失败；0xFF=尚未尝试。
    uint32_t Rx_Referee_Base_Count = 0U;
    uint32_t Rx_Big_Yaw_State_Count = 0U;          // 0x315累计接收帧数；用于确认下板回传持续在线。
    uint32_t Rx_Big_Yaw_State_Seq_Drop_Count = 0U; // 历史兼容量；0x315.seq改为命令ACK后不再用于状态帧丢帧判断。
    uint32_t Rx_Big_Yaw_State_Ack_Mismatch_Count = 0U; // 下板ACK落后当前0x313超过允许窗口的累计帧数。
    uint32_t Rx_Bullet_Speed_Count = 0U;

    uint32_t Last_Tx_Control_Tick = 0U;
    uint32_t Last_Tx_Gimbal_IMU_Tick = 0U;
    uint32_t Last_Tx_Big_Yaw_Command_Tick = 0U; // 最近发送0x313时的HAL毫秒Tick。
    uint32_t Last_Tx_Nav_Tick = 0U; // [2026-10-09] 保留原语义：最近尝试提交0x314的ms时间，不能作为发送成功证明。
    uint32_t Last_Rx_Referee_Base_Tick = 0U;
    uint32_t Last_Rx_Big_Yaw_State_Tick = 0U;       // 最近收到0x315时的HAL毫秒Tick。
    uint32_t Rx_Big_Yaw_State_Age_Ms = 0xFFFFFFFFU; // 0x315帧龄，单位ms；超过50ms判定离线。
    uint32_t Last_Rx_Bullet_Speed_Tick = 0U;
    bool Big_Yaw_State_Online = false; // 下板0x315在线判定；只表示状态帧新鲜。
    bool Big_Yaw_Command_Ack_Recent = false; // 0x315确认的0x313序号是否落后不超过3帧；大YAW解除反积分的必要条件。
    uint8_t Big_Yaw_Command_Ack_Lag = 0xFFU; // 当前上板0x313 seq减去下板ACK seq的模256差值。

    /* [0x310整机状态唯一真值源 2026-08-02]
     * 新增：直接显示Robot仲裁结果与DR16原始档位解释，定位“本地小YAW已运行、下板仍待机”的状态分叉。 */
    uint8_t Resolved_Robot_Status = 0U;       // Robot最终仲裁状态：0=待机，1=遥控，2=键鼠/特殊模式；0x310只发送此值。
    uint8_t Raw_DR16_Robot_Status = 0U;       // 仅用于诊断的DR16原始档位解释，不再直接决定0x310安全状态。
    bool Raw_DR16_Robot_Status_Valid = false; // DR16当前在线且原始档位可用于对照。
    bool Robot_Status_Mismatch = false;       // DR16原始解释与Robot最终仲裁结果是否不一致。
    uint32_t Robot_Status_Mismatch_Count = 0U; // 发生状态不一致的0x310构帧累计次数。
    /* [NUC导航CLion监测量 2026-09-07]
     * 新增：显示USB数据新鲜度和拨杆授权，区分“NUC没数据”与“有数据但未切导航档”。 */
    bool NUC_Source_Online = false;           // 上板USB解析器最近合法帧是否在超时内。
    bool NUC_Control_Request = false;          // 当前是否由DR16左拨杆DOWN请求导航接管。
    uint32_t NUC_Data_Age_Ms = 0xFFFFFFFFU;   // 最近合法NUC帧帧龄，单位ms。
};

extern Struct_BoardLink_Debug_Info BoardLink_Debug_Info;

class Class_Board_Link
{
public:
    void Init(CAN_HandleTypeDef *hcan,
              Class_Remote_VT13 *vt13,
              Class_DR16 *dr16,
              Class_Referee *referee,
              Class_Board_IMU *board_imu = nullptr,
              Class_DM_IMU *external_big_yaw_imu = nullptr,
              Class_NUC_Navigation *nuc_navigation = nullptr,
              Class_Gimbal *gimbal = nullptr);

    void TIM_5ms_Send_Gimbal_IMU_PeriodElapsedCallback();
    void TIM_10ms_Send_Accel();
    void TIM_1ms_Send_Control_PeriodElapsedCallback();
    void TIM_10ms_Send_PeriodElapsedCallback();
    void Send_Big_Yaw_Command(float yaw_target_deg, float yaw_rate_dps, uint8_t mode);
    void CAN_RxCpltCallback(Struct_CAN_Rx_Buffer *can_rx_message);

    /* [0x310整机状态唯一真值源 2026-08-02]
     * 新增：只接受Class_Robot完成遥控器/模式仲裁后的最终状态，禁止BoardLink再次独立决定待机。 */
    // [2026-09-13] 同时发布整机状态和底盘模式，避免两个报文各自解释S1。
    void Set_Resolved_Robot_Status(uint8_t robot_status, uint8_t chassis_mode);

    inline bool Is_Referee_Link_Online() const
    {
        return Referee_Link_Online;
    }

protected:
    Struct_CAN_Manage_Object *CAN_Manage_Object = nullptr;
    Class_Remote_VT13 *VT13 = nullptr;
    Class_DR16 *DR16 = nullptr;
    Class_Referee *Referee = nullptr;
    Class_Board_IMU *Board_IMU = nullptr;
    /* [双YAW反馈链 2026-08-01]
     * 新增：0x312只绑定安装在大YAW平台上的外置DM IMU，不复用枪口板载IMU。 */
    Class_DM_IMU *External_Big_Yaw_IMU = nullptr;
    uint32_t Last_Accel_Sequence_Sent = 0U;
    // 0x314 只读 0x0402 的导航快照。
    Class_NUC_Navigation *NUC_Navigation = nullptr;
    Class_Gimbal *Gimbal = nullptr;

    bool Referee_Link_Online = false;
    uint32_t Last_Referee_Rx_Tick = 0U;
    uint8_t Resolved_Robot_Status = 0U; // 0x310.byte0唯一发送源；初始化和非法输入均安全回落到待机0。
    // [2026-09-13] 0x310.byte3唯一发送源；由10ms状态仲裁更新，失能时复位到手动0。
    uint8_t Resolved_Chassis_Mode = BoardLink_Chassis_Mode_MANUAL;

    // [16路PID观测 2026-11-02] 组装区不供控制器使用，禁止把不同周期的角度/速度混成一次快照。
    // [底盘观测 2026-12-26] 独立组装区，禁止将不同采样的六轴数据混成一组。
    float Chassis_Twist_Pending_Values[6] = {};
    uint16_t Chassis_Twist_Pending_Seq = 0U;
    uint8_t Chassis_Twist_Pending_Mask = 0U;
    uint32_t Chassis_Twist_Pending_Tick = 0U;
    float Big_Yaw_PID_Pending_Values[4] = {};
    uint16_t Big_Yaw_PID_Pending_Seq = 0U;
    uint8_t Big_Yaw_PID_Pending_Mask = 0U;
    uint32_t Big_Yaw_PID_Pending_Tick = 0U;

    void Build_TX_Frame(Struct_BoardLink_Master_To_Slave_Control *frame) const;
    void Build_Gimbal_IMU_Frame(Struct_BoardLink_Master_To_Slave_Gimbal_IMU *frame) const;
    void Build_Nav_Frame(Struct_BoardLink_Master_To_Slave_Nav *frame);

    void Send_Control_Frame(const Struct_BoardLink_Master_To_Slave_Control &frame);
    void Send_Gimbal_IMU_Frame(const Struct_BoardLink_Master_To_Slave_Gimbal_IMU &frame);
    void Send_Big_Yaw_Command_Frame(const Struct_BoardLink_Master_To_Slave_Big_Yaw_Command &frame);
    void Send_Nav_Frame(const Struct_BoardLink_Master_To_Slave_Nav &frame);

    void Update_Referee_From_Base_Frame(const uint8_t *data);
    void Update_Big_Yaw_State_Frame(const uint8_t *data);
    void Update_Bullet_Speed_Frame(const uint8_t *data);
    void Update_Big_Yaw_PID_Frame(const uint8_t *data);
    void Update_Chassis_Twist_Frame(const uint8_t *data);
};

#endif /* ITA_BOARD_LINK_H */
