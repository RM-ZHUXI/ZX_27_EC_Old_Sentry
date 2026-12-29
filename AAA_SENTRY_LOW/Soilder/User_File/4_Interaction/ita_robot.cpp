#include "ita_robot.h"
#include "big_yaw_velocity.h" // [2026-09-15] 大YAW世界/关节速度换算。
#include "chassis_uart1_telemetry.h"
#include "usbd_cdc_if.h"
#include <cstring>
#include <cmath>

/* [双YAW板间协议 2026-08-01]
 * 修改：固定0x312为上板->下板外置大YAW IMU反馈；原下板弹速回传迁移到0x316，消除同ID双向异义。 */
static constexpr uint16_t BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_CONTROL = 0x310U;
static constexpr uint16_t BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_BIG_YAW_IMU = 0x312U;
/* [双YAW板间协议 2026-08-01]
 * 新增：0x313统一为BigYawCommand，0x315统一为下板BigYawState。 */
static constexpr uint16_t BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_BIG_YAW_COMMAND = 0x313U;
/* [NUC导航板间协议 2026-09-07]
 * 新增：0x314固定为上板NUC导航速度，下板只在明确导航请求且数据新鲜时采用。 */
static constexpr uint16_t BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_NAV = 0x314U;
static constexpr uint16_t BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_REFEREE_BASE = 0x311U;
static constexpr uint16_t BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_STATE = 0x315U;
static constexpr uint16_t BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BULLET_SPEED = 0x316U;
// [16路PID观测 2026-11-02] 新增下板->上板只读分片流，不改变0x315状态/ACK或0x313控制。
static constexpr uint16_t BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_PID = 0x317U;
// [底盘观测 2026-12-26] 独立只读上报，不复用控制/ACK帧。
static constexpr uint16_t BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST = 0x319U;

static constexpr uint8_t BOARD_LINK_BIG_YAW_COMMAND_MODE_DISABLED = 0U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_COMMAND_MODE_HOLD = 1U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_COMMAND_MODE_FOLLOW = 2U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_COMMAND_MODE_CRUISE = 3U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_COMMAND_MODE_RELATIVE_HOLD = 4U; // 0x313速度字段改作底盘转向

/* [大YAW启动世界零点协议常量 2026-08-02]
 * 新增：0x312低4位描述有效性，高4位是坐标epoch；下板必须先验证再接入闭环。 */
static constexpr uint8_t BOARD_LINK_BIG_YAW_IMU_ONLINE = 0x01U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_IMU_ANGLE_VALID = 0x02U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_IMU_RATE_VALID = 0x04U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_IMU_STARTUP_ZERO_VALID = 0x08U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_IMU_EPOCH_MASK = 0xF0U;

static constexpr uint8_t BOARD_LINK_BIG_YAW_STATE_IMU_ONLINE = 0x01U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_STATE_COMMAND_ONLINE = 0x02U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_STATE_MOTOR_FEEDBACK_ONLINE = 0x04U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_STATE_ARMED = 0x08U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_STATE_OUTPUT_ALLOWED = 0x10U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_STATE_STANDBY = 0x20U;
static constexpr uint8_t BOARD_LINK_BIG_YAW_STATE_CONTROL_FAULT = 0x40U;

static constexpr uint8_t BOARD_LINK_NAV_SOURCE_ONLINE = 0x01U;
static constexpr uint8_t BOARD_LINK_NAV_CONTROL_REQUEST = 0x02U;
static constexpr uint8_t BOARD_LINK_NAV_BIG_YAW_FRAME = 0x04U;
static constexpr uint32_t BOARD_LINK_NAV_TIMEOUT_MS = 100U;
static constexpr float BOARD_LINK_NAV_MAX_LINEAR_MPS = 5.0f;
static constexpr float BOARD_LINK_NAV_MAX_ANGULAR_RAD_S = 3.0f;

/* [大YAW调试状态机精简 2026-08-03]
 * 修改：首车双YAW解算验证阶段仅保留停止、等待使能、闭环运行三个可观察状态。 */
enum Enum_Big_Yaw_Control_State : uint8_t
{
    Big_Yaw_Control_State_STOPPED = 0U,       // 待机或关键输入无效，电机保持Exit。
    Big_Yaw_Control_State_ENABLING = 1U,      // 周期发送零速度Enter，等待0x31报告ENABLE。
    Big_Yaw_Control_State_ACTIVE = 2U,        // 反馈在线且ENABLE，执行低速世界角闭环。
};

enum Enum_Big_Yaw_Control_Block_Reason : uint8_t
{
    Big_Yaw_Block_None = 0U,
    Big_Yaw_Block_Output_Disabled = 1U,
    Big_Yaw_Block_Standby = 2U,
    Big_Yaw_Block_IMU = 3U,
    Big_Yaw_Block_Command = 4U,
    Big_Yaw_Block_Motor_Feedback = 5U,
    Big_Yaw_Block_Command_Disabled = 6U,
    Big_Yaw_Block_Target_Unsafe = 7U,
    /* [大YAW旧故障锁存删除 2026-08-03]
     * 删除已退出运行流程的Fault_Latched阻断码，避免调试时误判简化状态机仍存在故障锁存。 */
    /* [0x310控制链安全门 2026-08-02]
     * 新增：区分“操作者明确待机”和“0x310离线/非法”，二者都Exit但诊断原因不同。 */
    Big_Yaw_Block_Control_Link = 9U,
    /* [大YAW预使能模式门 2026-08-03]
     * 新增：BLOCKED/ENTER阶段只接受当前角零速度HOLD，禁止FOLLOW直接触发电机使能。 */
    Big_Yaw_Block_Prearm_Mode = 10U,
};

/* [大YAW高级故障枚举暂时移除 2026-08-03]
 * 删除进入超时、电机状态和方向不一致的锁存故障枚举；当前调试版只保留关键条件即时停机。 */

static constexpr uint8_t BIG_YAW_LINK_MAX_SEQ_DELTA = 4U;
static constexpr uint32_t BIG_YAW_LINK_STABLE_FRAME_REQUIRED = 3U;
static constexpr float BIG_YAW_IMU_FRAME_JUMP_LIMIT_DEG = 20.0f;
/* [双YAW大YAW命令速率门再次提升 2026-08-03]
 * 修改：配合上板121deg/s目标轨迹，将0x313目标角速度合法性上限由73同步提高到121deg/s；
 * 该量只负责接收命令合法性检查，最终电机速度仍受USER_BIG_YAW_MAX_WORLD_OMEGA_RAD_S限制。 */
static constexpr float BIG_YAW_COMMAND_RATE_LIMIT_DPS = 371.0f;

static_assert((USER_BIG_YAW_MOTOR_OUTPUT_SIGN == 1.0f) ||
              (USER_BIG_YAW_MOTOR_OUTPUT_SIGN == -1.0f),
              "Big-yaw motor output sign must be +1 or -1");
static_assert((USER_BIG_YAW_RELATIVE_ENCODER_SIGN == 1.0f) ||
              (USER_BIG_YAW_RELATIVE_ENCODER_SIGN == -1.0f),
              "Big-yaw relative encoder sign must be +1 or -1");

// 上板 → 下板 CAN 通信协议
/* [S1上档逆时针自转 2026-09-13]
 * 新增：0x310.byte3由保留字节改为明确底盘模式；必须与正式上板的枚举同步。
 * 同帧携带模式和速度，旧0x314导航请求不能覆盖刚切入的UP/MIDDLE。 */
enum Enum_BoardLink_Chassis_Mode : uint8_t
{
    BoardLink_Chassis_Mode_MANUAL = 0U,
    BoardLink_Chassis_Mode_SPIN_CCW = 1U,
    BoardLink_Chassis_Mode_NAVIGATION = 2U,
    BoardLink_Chassis_Mode_CHASSIS_FOLLOW = 3U,
};
struct Struct_BoardLink_Master_To_Slave_Control
{
    uint8_t robot_status;        // 0=待机, 1=遥控器模式, 2=键鼠/预留模式
    int8_t left_x;               // -100~100
    int8_t left_y;               // -100~100
    // [2026-09-13] byte3：0手动/1逆时针自转/2导航/3底盘跟随，不是右摇杆值或归一化角速度。
    uint8_t chassis_mode;
    int16_t small_yaw_relative_angle_cdeg; // byte4~5: 小YAW相对大YAW机械角，0.01deg，左正
    int16_t small_yaw_relative_rate_mradps; // byte6~7: 同源相对角速度，0.001rad/s，左正
};

static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Control) == 8U,
              "Master-to-slave control frame must remain 8 bytes");

/* [双YAW反馈链 2026-08-01]
 * 新增：与正式上板严格一致的8字节0x312外置大YAW IMU反馈结构。 */
#pragma pack(push, 1)
struct Struct_BoardLink_Master_To_Slave_Big_Yaw_IMU
{
    int32_t yaw_total_mdeg;   // 大YAW平台世界连续yaw，单位0.001deg
    int16_t yaw_rate_dps10;   // 同源差分角速度，单位0.1deg/s
    uint8_t status;           // bit0=在线, bit1=角有效, bit2=速率有效, bit3=启动零点有效, bit7:4=epoch
    uint8_t seq;              // 上板每帧递增
};

/* [大YAW闭环板间协议 2026-08-02]
 * 修改：0x313作为正式世界目标命令；0x315回传真实控制状态并用seq确认最近接受的0x313。 */
struct Struct_BoardLink_Master_To_Slave_Big_Yaw_Command
{
    int32_t yaw_target_mdeg;
    int16_t yaw_rate_dps10;
    uint8_t mode;
    uint8_t seq;
};

/* [NUC导航板间协议 2026-09-07]
 * 新增：与正式上板0x314严格同构，线速度mm/s、角速度mrad/s，避免直接在CAN上传float。 */
struct Struct_BoardLink_Master_To_Slave_Nav
{
    int16_t vx_mmps;
    int16_t vy_mmps;
    int16_t vz_mradps;
    uint8_t status;
    uint8_t seq;
};

struct Struct_BoardLink_Slave_To_Master_Big_Yaw_State
{
    int32_t yaw_actual_mdeg;
    int16_t yaw_rate_dps10;
    uint8_t status;
    uint8_t seq;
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

/* [16路PID观测 2026-11-02] 与上板同名结构一致，四片共用一次快照及sample_seq；index顺序为角目标/反馈、世界速度目标/反馈。 */
struct Struct_BoardLink_Slave_To_Master_Big_Yaw_PID
{
    float value;
    uint16_t sample_seq;
    uint8_t index;
    uint8_t valid;
};
#pragma pack(pop)

static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Big_Yaw_IMU) == 8U,
              "Big yaw IMU board-link frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Big_Yaw_Command) == 8U,
              "BigYawCommand board-link frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Master_To_Slave_Nav) == 8U,
              "Navigation board-link frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Big_Yaw_State) == 8U,
              "BigYawState board-link frame must be 8 bytes");
static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Big_Yaw_PID) == 8U,
              "BigYaw PID fragment must be 8 bytes");

static_assert(sizeof(Struct_BoardLink_Slave_To_Master_Chassis_Twist) == 8U, "Chassis twist fragment must be 8 bytes");

Struct_BoardLink_Master_To_Slave_Control pkg;

/* [大YAW正式反馈链 2026-08-02]
 * 修改：直接可监测的下板接收诊断量；通过epoch和稳定帧检查后写入独占大YAW安全控制器。 */
/* [双YAW下板监测量中文说明 2026-08-02]
 * 修改：逐项补充0x312/0x313/0x315诊断量的单位与用途，并由安全状态机接入大YAW电机。 */
volatile uint32_t BoardLink_Big_Yaw_Imu_Rx_Count = 0U;          // 下板累计收到0x312大YAW IMU反馈的帧数。
volatile uint32_t BoardLink_Big_Yaw_Imu_Last_Rx_Tick = 0U;     // 最近收到0x312时的HAL毫秒Tick。
volatile uint32_t BoardLink_Big_Yaw_Imu_Age_Ms = 0xFFFFFFFFU;  // 0x312帧龄，单位ms；超过50ms判定IMU链路离线。
volatile uint32_t BoardLink_Big_Yaw_Imu_Seq_Drop_Count = 0U;   // 0x312序号不连续累计次数。
volatile int32_t BoardLink_Big_Yaw_Total_Mdeg = 0;             // 0x312连续大YAW角原始定点值，单位0.001deg。
volatile int16_t BoardLink_Big_Yaw_Rate_Dps10 = 0;             // 0x312大YAW角速度原始定点值，单位0.1deg/s。
volatile float BoardLink_Big_Yaw_World_Deg = 0.0f;             // 换算后的大YAW世界连续角，单位deg。
volatile float BoardLink_Big_Yaw_Rate_Dps = 0.0f;              // 换算后的大YAW世界角速度，单位deg/s。
volatile uint8_t BoardLink_Big_Yaw_Imu_Status = 0U;            // 0x312状态位：bit0在线、bit1连续角有效、bit2角速度有效。
volatile uint8_t BoardLink_Big_Yaw_Imu_Seq = 0U;               // 最近收到的0x312递增序号。
volatile bool BoardLink_Big_Yaw_Imu_Online = false;            // 下板对0x312大YAW IMU链路的最终在线判定。
/* [大YAW启动世界零点监测 2026-08-02]
 * 新增：epoch改变、序号大跳或角度突跳会清稳定计数，使控制器先Exit后重新握手。 */
volatile uint8_t BoardLink_Big_Yaw_Coordinate_Epoch = 0U;       // 0x312 status.bit7:4，本次上板启动坐标标识。
volatile bool BoardLink_Big_Yaw_Startup_Zero_Valid = false;     // 0x312是否声明“启动方向=0deg”坐标已建立。
volatile uint32_t BoardLink_Big_Yaw_Coordinate_Stable_Frame_Count = 0U; // 当前epoch连续通过检查的0x312帧数。
volatile uint32_t BoardLink_Big_Yaw_Coordinate_Reset_Count = 0U; // 检测到epoch改变/序号重启的累计次数。
volatile uint32_t BoardLink_Big_Yaw_Imu_Jump_Reject_Count = 0U; // 单帧世界角跳变超过20deg的拒绝次数。

/* [双YAW板间协议 2026-08-01]
 * 新增：下板直接可监测的0x313命令状态；本批次不会把这些量写入chassis或motor_yaw。 */
volatile uint32_t BoardLink_Big_Yaw_Command_Rx_Count = 0U;         // 下板累计收到0x313大YAW命令的帧数。
volatile uint32_t BoardLink_Big_Yaw_Command_Last_Rx_Tick = 0U;    // 最近收到0x313时的HAL毫秒Tick。
volatile uint32_t BoardLink_Big_Yaw_Command_Age_Ms = 0xFFFFFFFFU; // 0x313命令帧龄，单位ms；超时必须禁止控制。
volatile uint32_t BoardLink_Big_Yaw_Command_Seq_Drop_Count = 0U;  // 0x313序号不连续累计次数。
volatile uint32_t BoardLink_Big_Yaw_Command_Invalid_Count = 0U;   // 0x313长度或mode非法的累计次数。
volatile int32_t BoardLink_Big_Yaw_Command_Target_Mdeg = 0;       // 0x313大YAW连续目标原始定点值，单位0.001deg。
volatile int16_t BoardLink_Big_Yaw_Command_Rate_Dps10 = 0;        // 0x313目标角速度前馈原始值，单位0.1deg/s。
volatile float BoardLink_Big_Yaw_Command_Target_Deg = 0.0f;       // 换算后的大YAW世界连续目标，单位deg。
volatile float BoardLink_Big_Yaw_Command_Rate_Dps = 0.0f;         // 换算后的大YAW目标角速度前馈，单位deg/s。
volatile uint8_t BoardLink_Big_Yaw_Command_Mode = BOARD_LINK_BIG_YAW_COMMAND_MODE_DISABLED; // 0=失能，1=HOLD，2=FOLLOW，3=CRUISE，4=相对保持。
volatile uint8_t BoardLink_Big_Yaw_Command_Seq = 0U;               // 最近收到的0x313递增序号。
volatile bool BoardLink_Big_Yaw_Command_Last_Frame_Valid = false;  // 最近0x313是否通过长度和mode检查。
volatile bool BoardLink_Big_Yaw_Command_Online = false;            // 0x313是否在超时内持续到达；mode=0也可在线但无输出权限。
volatile uint8_t BoardLink_Big_Yaw_Command_Ack_Seq = 0U;            // 最近一帧真正通过检查的0x313序号；由0x315原样确认。
volatile uint32_t BoardLink_Big_Yaw_Command_Stable_Frame_Count = 0U; // 连续通过mode/序号/目标范围检查的0x313帧数。

/* [大YAW闭环状态回传 2026-08-02]
 * 修改：0x315发送真实armed/output/fault状态和大YAW电机反馈诊断。 */
volatile uint32_t BoardLink_Big_Yaw_State_Tx_Count = 0U;           // 下板累计发送0x315状态帧数。
volatile uint32_t BoardLink_Big_Yaw_State_Last_Tx_Tick = 0U;      // 最近发送0x315时的HAL毫秒Tick。
volatile int32_t BoardLink_Big_Yaw_State_Actual_Mdeg = 0;         // 0x315回传的大YAW连续反馈，单位0.001deg；当前来自0x312。
volatile int16_t BoardLink_Big_Yaw_State_Rate_Dps10 = 0;          // 0x315回传的大YAW角速度，单位0.1deg/s。
volatile uint8_t BoardLink_Big_Yaw_State_Status = 0U;             // 0x315状态位：IMU/命令/电机/armed/输出/待机。
volatile uint8_t BoardLink_Big_Yaw_State_Seq = 0U;                // 0x315确认的最近有效0x313序号ACK。
volatile uint32_t BoardLink_Big_Yaw_Motor_Feedback_Rx_Count = 0U; // 下板大YAW 4310反馈累计接收帧数。
volatile uint32_t BoardLink_Big_Yaw_Motor_Feedback_Last_Rx_Tick = 0U; // 最近收到大YAW电机反馈的HAL毫秒Tick。
volatile uint32_t BoardLink_Big_Yaw_Motor_Feedback_Age_Ms = 0xFFFFFFFFU; // 大YAW电机反馈帧龄，单位ms。
volatile bool BoardLink_Big_Yaw_Motor_Feedback_Online = false;    // 大YAW 4310反馈是否在线。
/* [大YAW电机状态直接观测 2026-08-02]
 * 新增：缓存底层4310控制状态，供CLion直接查看，不在实时监测中调用getter。 */
volatile uint8_t BoardLink_Big_Yaw_Motor_Control_Status = static_cast<uint8_t>(Motor_DM_Control_Status_DISABLE);
volatile bool BoardLink_Big_Yaw_Control_Armed = false;            // 简化调试版：0x31在线且电机报告ENABLE时为true。

/* [大YAW低速闭环直接监测量 2026-08-02]
 * 新增：控制目标、反馈、最终速度与状态机全部公开为变量，便于CLion实时监测和首车安全确认。 */
volatile uint8_t BoardLink_Big_Yaw_Control_State = Big_Yaw_Control_State_STOPPED;
volatile uint8_t BoardLink_Big_Yaw_Control_Block_Reason = Big_Yaw_Block_Standby;
/* [大YAW阻断原因真实计数 2026-08-03]
 * 新增：只在阻断原因数值真正变化时累加，区别于CLion“更改”列的采样刷新次数。 */
volatile uint32_t BoardLink_Big_Yaw_Control_Block_Transition_Count = 0U;
volatile uint8_t BoardLink_Big_Yaw_Control_Fault_Code = 0U; // 精简调试版不锁存高级故障，固定为0。
volatile bool BoardLink_Big_Yaw_Control_Output_Allowed = false;
volatile bool BoardLink_Big_Yaw_Control_Output_Active = false;
volatile float BoardLink_Big_Yaw_Control_Target_Deg = 0.0f;
volatile float BoardLink_Big_Yaw_Control_Feedback_Deg = 0.0f;
volatile float BoardLink_Big_Yaw_Control_Error_Deg = 0.0f;
volatile float BoardLink_Big_Yaw_Control_World_Omega_Rad_S = 0.0f;
volatile float BoardLink_Big_Yaw_Control_Motor_Omega_Rad_S = 0.0f;
// [2026-11-02] Mapped spin-feedforward rad/s, subtracted before the motor output sign.
volatile float BoardLink_Big_Yaw_Spin_Feedforward_Target_Rad_S = 0.0f;
volatile float BoardLink_Big_Yaw_Spin_Feedforward_Rad_S = 0.0f;
// [自转补偿诊断 2026-09-15] 世界与关节速度同为逆时针正；直接加入CLion，不调用函数。
volatile float BoardLink_Big_Yaw_Chassis_Rate_Raw_Rad_S = 0.0f; // IMU世界速度减关节速度。
volatile float BoardLink_Big_Yaw_Chassis_Rate_Rad_S = 0.0f; // [2026-09-21] 滤波后的底盘转速估计，仅供诊断，不再参与电机输出。
volatile bool BoardLink_Big_Yaw_Chassis_Rate_Valid = false; // [2026-09-21] 仅表示诊断样本配对合格，不再是大YAW使能条件。
volatile int32_t BoardLink_Big_Yaw_Rate_Pair_Skew_Ms = 0; // IMU接收时刻减电机接收时刻，ms。
volatile bool BoardLink_Big_Yaw_Motor_Rate_Saturated = false; // [2026-09-21] 最终关节限幅是否截断闭环指令；不表示此前世界速度限幅是否发生。
volatile uint32_t BoardLink_Big_Yaw_Control_Zero_Hold_Age_Ms = 0U;
/* [大YAW Enter握手直接监测量 2026-08-03]
 * 新增：公开Enter前置安全门、等待反馈时长和超时次数，便于CLion直接区分“未允许使能”和“已发Enter但无0x31”。 */
volatile bool BoardLink_Big_Yaw_Control_Prearm_Ready = false;
volatile uint32_t BoardLink_Big_Yaw_Control_Enter_Wait_Age_Ms = 0U;
volatile uint32_t BoardLink_Big_Yaw_Control_Enter_Timeout_Count = 0U;
volatile uint32_t BoardLink_Big_Yaw_Control_Enter_Count = 0U;
volatile uint32_t BoardLink_Big_Yaw_Control_Arm_Count = 0U;
volatile uint32_t BoardLink_Big_Yaw_Control_Disarm_Count = 0U;
volatile uint32_t BoardLink_Big_Yaw_Control_Direction_Mismatch_Ms = 0U;
/* [大YAW阻断态Exit自愈 2026-08-02]
 * 新增：记录最近Exit与阻断态意外ENABLE补发次数，直接证明安全失能是否真正执行。 */
volatile uint32_t BoardLink_Big_Yaw_Control_Last_Exit_Tick = 0U;
volatile uint32_t BoardLink_Big_Yaw_Control_Unexpected_Enable_Exit_Count = 0U;

/* [NUC导航与底盘坐标监测 2026-09-07]
 * 新增：0x314输入、0x310手动缓存、确定性来源仲裁及大YAW机械相对角全部公开供CLion观察。 */
volatile uint32_t BoardLink_Nav_Rx_Count = 0U;
volatile uint32_t BoardLink_Nav_Last_Rx_Tick = 0U;
volatile uint32_t BoardLink_Nav_Age_Ms = 0xFFFFFFFFU;
volatile uint32_t BoardLink_Nav_Invalid_Dlc_Count = 0U;
volatile uint32_t BoardLink_Nav_Invalid_Value_Count = 0U;
volatile uint32_t BoardLink_Nav_Seq_Drop_Count = 0U;
volatile bool BoardLink_Nav_Last_Frame_Valid = false;
volatile bool BoardLink_Nav_Link_Online = false;
volatile bool BoardLink_Nav_Source_Online = false;
volatile bool BoardLink_Nav_Control_Request = false;
volatile bool BoardLink_Nav_Control_Active = false;
volatile uint8_t BoardLink_Nav_Status = 0U;
volatile uint8_t BoardLink_Nav_Seq = 0U;
volatile float BoardLink_Nav_Target_Forward_Mps = 0.0f;
volatile float BoardLink_Nav_Target_Left_Mps = 0.0f;
volatile float BoardLink_Nav_Target_Wz_Rad_S = 0.0f;
volatile float BoardLink_RC_Target_Forward_Mps = 0.0f;
volatile float BoardLink_RC_Target_Left_Mps = 0.0f;
/* [S1上档逆时针自转 2026-09-13]
 * 新增：下板每1ms将当前有效模式换算成RC角速度，供CLion直接监测；失联/非UP时为0。 */
volatile float BoardLink_RC_Target_Wz_Rad_S = 0.0f;
Big_Yaw_Velocity::Relative_Hold Chassis_Follow_Joint;
volatile float BoardLink_Chassis_Follow_Turn_Rad_S = 0.0f; // 仅0x313模式4的右杆转向，左正
volatile uint8_t BoardLink_Chassis_Command_Source = 0U;
volatile float BoardLink_Chassis_Selected_Forward_Mps = 0.0f;
volatile float BoardLink_Chassis_Selected_Left_Mps = 0.0f;
volatile float BoardLink_Chassis_Selected_Wz_Rad_S = 0.0f;
volatile float BoardLink_Big_Yaw_Motor_Raw_Angle_Rad = 0.0f;
volatile float BoardLink_Big_Yaw_Motor_Raw_Rate_Rad_S = 0.0f;
volatile float BoardLink_Big_Yaw_Relative_Angle_Rad = 0.0f;
volatile float BoardLink_Big_Yaw_Relative_Rate_Rad_S = 0.0f;
volatile bool BoardLink_Big_Yaw_Relative_Feedback_Valid = false;

// 0x310中的小YAW机械反馈；仅用于底盘坐标转换，不增加独立有效/超时门控。
volatile float BoardLink_Small_Yaw_Relative_Angle_Rad = 0.0f;
volatile float BoardLink_Small_Yaw_Relative_Rate_Rad_S = 0.0f;

namespace
{
bool Big_Yaw_IMU_Previous_Frame_Valid = false;
int32_t Big_Yaw_IMU_Previous_Total_Mdeg = 0;
uint8_t Big_Yaw_IMU_Previous_Epoch = 0U;
bool Big_Yaw_Command_Previous_Seq_Valid = false;
uint32_t Big_Yaw_Control_State_Enter_Tick = 0U;
uint32_t Big_Yaw_Control_Last_Enter_Tick = 0U;
bool Big_Yaw_Control_Enter_Sent = false;
uint8_t Big_Yaw_Control_Send_Divider = 0U;

enum Enum_Chassis_Command_Source : uint8_t
{
    Chassis_Command_Source_STOPPED = 0U,
    Chassis_Command_Source_RC = 1U,
    Chassis_Command_Source_NUC = 2U,
    Chassis_Command_Source_NAV_WAIT = 3U,
    Chassis_Command_Source_FOLLOW = 5U,
    Chassis_Command_Source_SPIN_CCW = 4U, // [2026-09-13] UP：手动平移+固定逆时针自转。
};

float Wrap_Rad_To_Pi(float angle_rad)
{
    while (angle_rad > PI) angle_rad -= 2.0f * PI;
    while (angle_rad < -PI) angle_rad += 2.0f * PI;
    return angle_rad;
}

/**
 * @brief 每1ms仲裁底盘目标及旋转斜坡使能；待机/断链/导航等待均旁路斜坡立即停车。
 * @details 无参数；仅SPIN_CCW与手动RC允许旋转平滑，RC目标为零时用于正常退出。
 */
void Update_Chassis_Command_1ms()
{
    /* [底盘控制源确定性仲裁 2026-09-07]
     * 新增：每1ms按“待机/断链停车 > 导航档等待 > 合法NUC > 手动RC”唯一顺序选源，
     * 禁止0x310与0x314在CAN回调里按偶然到达顺序互相覆盖。 */
    if (BoardLink_Nav_Last_Rx_Tick == 0U)
    {
        BoardLink_Nav_Age_Ms = 0xFFFFFFFFU;
        BoardLink_Nav_Link_Online = false;
    }
    else
    {
        BoardLink_Nav_Age_Ms = HAL_GetTick() - BoardLink_Nav_Last_Rx_Tick;
        BoardLink_Nav_Link_Online = (BoardLink_Nav_Age_Ms <= BOARD_LINK_NAV_TIMEOUT_MS) &&
            BoardLink_Nav_Last_Frame_Valid;
    }

    float selected_forward_mps = 0.0f;
    float selected_left_mps = 0.0f;
    float selected_wz_rad_s = 0.0f;
    uint8_t selected_source = Chassis_Command_Source_STOPPED;
    BoardLink_Nav_Control_Active = false;

    const bool whole_robot_active = BoardLink_Control_Online &&
        (BoardLink_Control_Robot_Status != 0U);
    /* [S1上档逆时针自转 2026-09-13]
     * 新增：只有新鲜0x310的UP模式产生正Wz；通信失效时当前周期清零，不保存旧旋转目标。 */
    BoardLink_RC_Target_Wz_Rad_S = (whole_robot_active &&
        BoardLink_Control_Chassis_Mode == BoardLink_Chassis_Mode_SPIN_CCW) ?
        USER_CHASSIS_SPIN_CCW_WZ_RAD_S : 0.0f;
    if (whole_robot_active)
    {
        /* [S1上档逆时针自转 2026-09-13]
         * 修改：以0x310模式为控制权唯一来源；切离DOWN立即忽略残留0x314请求。
         * 切入DOWN必须等0x314也声明请求且数据合法后才运行，否则保持NAV_WAIT零速。 */
        if (BoardLink_Control_Chassis_Mode == BoardLink_Chassis_Mode_NAVIGATION)
        {
            const bool navigation_ready = BoardLink_Nav_Link_Online &&
                BoardLink_Nav_Control_Request &&
                BoardLink_Nav_Source_Online &&
                ((BoardLink_Nav_Status & BOARD_LINK_NAV_BIG_YAW_FRAME) != 0U);
            if (navigation_ready)
            {
                selected_forward_mps = BoardLink_Nav_Target_Forward_Mps;
                selected_left_mps = BoardLink_Nav_Target_Left_Mps;
                selected_wz_rad_s = BoardLink_Nav_Target_Wz_Rad_S;
                selected_source = Chassis_Command_Source_NUC;
                BoardLink_Nav_Control_Active = true;
                // Navigation uses big-YAW-relative-to-chassis feedback only.
                // Override the muzzle feedback installed earlier in this same 1ms cycle;
                // RC/SPIN keep the original muzzle angle/rate and validity condition.
                Robot::chassis.Set_Big_Yaw_Frame_Feedback(
                    BoardLink_Big_Yaw_Relative_Angle_Rad,
                    BoardLink_Big_Yaw_Relative_Rate_Rad_S,
                    BoardLink_Big_Yaw_Relative_Feedback_Valid);
            }
            else
            {
                /* [导航掉线停车 2026-09-07]
                 * 新增：操作者已选择导航档但NUC/0x314未就绪时保持零速，不突然执行旧摇杆目标。 */
                selected_source = Chassis_Command_Source_NAV_WAIT;
            }
        }
        else if (BoardLink_Control_Chassis_Mode == BoardLink_Chassis_Mode_CHASSIS_FOLLOW)
        {
            // 0x310和0x313异步到达。只接受成对的跟随命令，握手阶段不沿用上档自转。
            if (BoardLink_Big_Yaw_Command_Online &&
                BoardLink_Big_Yaw_Command_Mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_RELATIVE_HOLD &&
                BoardLink_Big_Yaw_Relative_Feedback_Valid && BoardLink_Big_Yaw_Imu_Online &&
                BoardLink_Big_Yaw_Control_Armed && Chassis_Follow_Joint.captured)
            {
                selected_forward_mps = BoardLink_RC_Target_Forward_Mps;
                selected_left_mps = BoardLink_RC_Target_Left_Mps;
                selected_wz_rad_s = BoardLink_Chassis_Follow_Turn_Rad_S;
                selected_source = Chassis_Command_Source_FOLLOW;
            }
        }
        else
        {
            selected_forward_mps = BoardLink_RC_Target_Forward_Mps;
            selected_left_mps = BoardLink_RC_Target_Left_Mps;
            /* [S1上档逆时针自转 2026-09-13]
             * 新增：沿用大YAW前向平移，仅UP叠加自转；角速度通过统一接口换算，禁止CAN回调直接写轮速。 */
            selected_wz_rad_s = BoardLink_RC_Target_Wz_Rad_S;
            selected_source = (BoardLink_Control_Chassis_Mode == BoardLink_Chassis_Mode_SPIN_CCW) ?
                Chassis_Command_Source_SPIN_CCW : Chassis_Command_Source_RC;
        }
    }

    BoardLink_Chassis_Command_Source = selected_source;
    BoardLink_Chassis_Selected_Forward_Mps = selected_forward_mps;
    BoardLink_Chassis_Selected_Left_Mps = selected_left_mps;
    BoardLink_Chassis_Selected_Wz_Rad_S = selected_wz_rad_s;
    // [2026-12-13] 将失能与正常零速命令分开；导航等待/断链必须立即写零电流。
    Robot::chassis.Set_Control_Enabled(
        selected_source == Chassis_Command_Source_RC ||
        selected_source == Chassis_Command_Source_SPIN_CCW ||
        selected_source == Chassis_Command_Source_FOLLOW ||
        selected_source == Chassis_Command_Source_NUC);
    Robot::chassis.Set_Rotation_Ramp_Enabled(
        selected_source == Chassis_Command_Source_SPIN_CCW || selected_source == Chassis_Command_Source_RC ||
        selected_source == Chassis_Command_Source_FOLLOW);
    Robot::chassis.Set_Big_Yaw_Frame_Target(selected_forward_mps,
                                            selected_left_mps,
                                            selected_wz_rad_s);
}
}

/*@brief 发送裁判系统数据给上板（CAN2）
 * @note 拆成两个独立 CAN ID 发送，每帧不超过 8 字节
 *       ID 0x311: 裁判基础数据 (stage_enum, stage_remain_time, current_hp, middle_buff_status)
 *       ID 0x316: 弹速 (bullet_speed)，0x312已保留给上板大YAW IMU反馈
 */
void Send_RefereeData_To_UpperBoard() {
    // ==================== 第一帧：裁判基础数据 ====================
    struct __attribute__((packed)) {

        uint8_t stage_enum;       // 1 字节
        uint16_t stage_remain;    // 2 字节
        uint16_t current_hp;      // 2 字节
        uint8_t middle_buff;      // 1 字节
    } basePkg;  // 总计 6 字节


    basePkg.stage_enum = Robot::referee.Get_Game_Progress();
    basePkg.stage_remain = Robot::referee.Get_Stage_Remain_Time();
    basePkg.current_hp = Robot::referee.Get_Current_HP();
    basePkg.middle_buff = Robot::referee.Robot_Buff.Defend_Buff_Percent;

    CAN_Send_Data(&hcan2, BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_REFEREE_BASE, (uint8_t*)&basePkg, 6);

    // ==================== 第二帧：弹速 ====================
    struct __attribute__((packed)) {
        float bullet_speed;       // 4 字节

    } shootPkg;  // 总计 4 字节

    shootPkg.bullet_speed = Robot::referee.Get_Shoot_Initial_Speed();

    /* [双YAW板间协议 2026-08-01]
     * 修改：弹速从0x312迁到0x316，避免与上板外置IMU反馈发生CAN仲裁/语义冲突。 */
    CAN_Send_Data(&hcan2, BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BULLET_SPEED, (uint8_t*)&shootPkg, 4);
}
static float Big_Yaw_Clamp(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static void Big_Yaw_Control_Reset_PID_To_Feedback()
{
    /* [大YAW PID无扰同步 2026-08-02]
     * 新增：每次失能/重新握手都把PID目标与反馈同步到当前世界角并清积分，禁止沿用旧epoch或旧目标历史。 */
    /* [大YAW编译修复 2026-08-02]
     * 修复：避免局部常量名与drv_math.h的DEG_TO_RAD宏冲突。 */
    constexpr float BIG_YAW_DEG_TO_RAD_FACTOR = 0.01745329251994329577f;
    const float feedback_rad = BoardLink_Big_Yaw_World_Deg * BIG_YAW_DEG_TO_RAD_FACTOR;
    motor_yaw.PID_Only_Angle.Set_Target(feedback_rad);
    motor_yaw.PID_Only_Angle.Set_Now(feedback_rad);
    motor_yaw.PID_Only_Angle.Set_Integral_Error(0.0f);
}

static void Big_Yaw_Control_Set_Block_Reason(uint8_t block_reason)
{
    /* [大YAW阻断原因真实计数 2026-08-03]
     * 新增：只有原因数值真正改变才累计一次；CLion“更改”列只是采样刷新次数，不能代表状态跳变次数。 */
    if (BoardLink_Big_Yaw_Control_Block_Reason != block_reason)
    {
        BoardLink_Big_Yaw_Control_Block_Reason = block_reason;
        ++BoardLink_Big_Yaw_Control_Block_Transition_Count;
    }
}

static void Big_Yaw_Control_Stop(uint8_t block_reason)
{
    /* [大YAW调试版关键失能 2026-08-03]
     * 修改：精简为速度清零、关键状态清零和必要时Exit；不再进入故障锁存或多级恢复状态。 */
    const uint32_t now_tick = HAL_GetTick();
    const bool block_transition = Big_Yaw_Control_Enter_Sent ||
        (BoardLink_Big_Yaw_Control_State != Big_Yaw_Control_State_STOPPED);
    const bool motor_unexpectedly_enabled =
        BoardLink_Big_Yaw_Motor_Control_Status ==
        static_cast<uint8_t>(Motor_DM_Control_Status_ENABLE);
    const bool retry_exit_due = motor_unexpectedly_enabled &&
        ((BoardLink_Big_Yaw_Control_Last_Exit_Tick == 0U) ||
         ((now_tick - BoardLink_Big_Yaw_Control_Last_Exit_Tick) >= 100U));
    const bool need_exit = block_transition || retry_exit_due;
    Chassis_Follow_Joint.active = false;
    motor_yaw.Set_Control_Omega(0.0f);
    BoardLink_Big_Yaw_Control_World_Omega_Rad_S = 0.0f;
    BoardLink_Big_Yaw_Control_Motor_Omega_Rad_S = 0.0f;
    BoardLink_Big_Yaw_Spin_Feedforward_Target_Rad_S = 0.0f;
    BoardLink_Big_Yaw_Spin_Feedforward_Rad_S = 0.0f;
    BoardLink_Big_Yaw_Motor_Rate_Saturated = false; // [2026-09-15] 停机时清除过期的限幅指示。
    BoardLink_Big_Yaw_Control_Output_Allowed = false;
    BoardLink_Big_Yaw_Control_Output_Active = false;
    BoardLink_Big_Yaw_Control_Armed = false;
    BoardLink_Big_Yaw_Control_Zero_Hold_Age_Ms = 0U;
    BoardLink_Big_Yaw_Control_Prearm_Ready = false;
    BoardLink_Big_Yaw_Control_Enter_Wait_Age_Ms = 0U;
    Big_Yaw_Control_Set_Block_Reason(block_reason);
    BoardLink_Big_Yaw_Control_State = Big_Yaw_Control_State_STOPPED;
    BoardLink_Big_Yaw_Control_Direction_Mismatch_Ms = 0U;
    Big_Yaw_Control_Enter_Sent = false;
    Big_Yaw_Control_Send_Divider = 0U;
    Big_Yaw_Control_Reset_PID_To_Feedback();
    if (need_exit)
    {
        motor_yaw.CAN_Send_Exit();
        BoardLink_Big_Yaw_Control_Last_Exit_Tick = now_tick;
        if (retry_exit_due)
        {
            ++BoardLink_Big_Yaw_Control_Unexpected_Enable_Exit_Count;
        }
        ++BoardLink_Big_Yaw_Control_Disarm_Count;
    }
}

static void Update_Big_Yaw_Control_1ms()
{
    constexpr float BIG_YAW_DEG_TO_RAD_FACTOR = 0.01745329251994329577f;
    const uint32_t now_tick = HAL_GetTick();
    /* [0x310控制链安全门 2026-08-02]
     * 修复：大YAW不再只相信可能长期停留的最后一个m_robot_status；帧超时或状态非法必须独立阻断。
     * 故障锁存只允许由“在线且明确收到状态0”清除，断线不能冒充操作者复位。 */
    const bool control_link_online = BoardLink_Control_Online;
    const bool explicit_standby = control_link_online &&
        (BoardLink_Control_Robot_Status == 0U);
    const Enum_Motor_DM_Control_Status_Normal motor_control_status =
        motor_yaw.Get_Control_Status();
    /* [大YAW电机状态直接观测 2026-08-02]
     * 修改：每个控制周期同步一次底层状态，保证CLion监测值与本周期安全判断使用同一快照。 */
    BoardLink_Big_Yaw_Motor_Control_Status = static_cast<uint8_t>(motor_control_status);

    BoardLink_Big_Yaw_Control_Feedback_Deg = BoardLink_Big_Yaw_World_Deg;
    const bool cruise = BoardLink_Big_Yaw_Command_Mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_CRUISE;
    const bool relative_hold = BoardLink_Big_Yaw_Command_Mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_RELATIVE_HOLD;
    const bool chassis_follow = BoardLink_Control_Chassis_Mode == BoardLink_Chassis_Mode_CHASSIS_FOLLOW;
    const bool joint_mode = relative_hold || chassis_follow;
    BoardLink_Big_Yaw_Control_Target_Deg = (cruise || joint_mode) ? BoardLink_Big_Yaw_World_Deg :
        BoardLink_Big_Yaw_Command_Target_Deg;
    BoardLink_Big_Yaw_Control_Error_Deg =
        BoardLink_Big_Yaw_Control_Target_Deg - BoardLink_Big_Yaw_Control_Feedback_Deg;
    BoardLink_Big_Yaw_Control_Output_Allowed = false;
    BoardLink_Big_Yaw_Control_Output_Active = false;
    BoardLink_Big_Yaw_Control_Prearm_Ready = false;
    BoardLink_Big_Yaw_Control_Enter_Wait_Age_Ms =
        (BoardLink_Big_Yaw_Control_State == Big_Yaw_Control_State_ENABLING) ?
        (now_tick - Big_Yaw_Control_State_Enter_Tick) : 0U;
    /* [大YAW调试版故障语义精简 2026-08-03]
     * 修改：取消锁存故障状态；Fault_Code保持0，当前不能运行的原因只看稳定优先级的Block_Reason。 */
    BoardLink_Big_Yaw_Control_Fault_Code = 0U;

#if !USER_BIG_YAW_ENABLE_MOTOR_OUTPUT
    Big_Yaw_Control_Stop(Big_Yaw_Block_Output_Disabled);
    return;
#endif
    if (!control_link_online)
    {
        Big_Yaw_Control_Stop(Big_Yaw_Block_Control_Link);
        return;
    }
    if (explicit_standby)
    {
        Big_Yaw_Control_Stop(Big_Yaw_Block_Standby);
        return;
    }
    if (!BoardLink_Big_Yaw_Imu_Online)
    {
        Big_Yaw_Control_Stop(Big_Yaw_Block_IMU);
        return;
    }
    if (!BoardLink_Big_Yaw_Command_Online)
    {
        Big_Yaw_Control_Stop(Big_Yaw_Block_Command);
        return;
    }
    if (BoardLink_Big_Yaw_Command_Mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_DISABLED)
    {
        Big_Yaw_Control_Stop(Big_Yaw_Block_Command_Disabled);
        return;
    }
    const bool target_safe = std::isfinite(BoardLink_Big_Yaw_Control_Target_Deg) &&
        std::isfinite(BoardLink_Big_Yaw_Control_Feedback_Deg) &&
        std::isfinite(BoardLink_Big_Yaw_Command_Rate_Dps) &&
        (std::fabs(BoardLink_Big_Yaw_Control_Error_Deg) <= USER_BIG_YAW_MAX_TARGET_ERROR_DEG) &&
        (std::fabs(BoardLink_Big_Yaw_Command_Rate_Dps) <= BIG_YAW_COMMAND_RATE_LIMIT_DPS);
    if (!target_safe)
    {
        Big_Yaw_Control_Stop(Big_Yaw_Block_Target_Unsafe);
        return;
    }

    if (BoardLink_Big_Yaw_Motor_Feedback_Online &&
        (motor_control_status != Motor_DM_Control_Status_DISABLE) &&
        (motor_control_status != Motor_DM_Control_Status_ENABLE))
    {
        /* [大YAW调试版电机错误处理 2026-08-03]
         * 修改：收到明确错误状态时直接Exit但不进入锁存故障；排除硬件错误后可自动重新调试。 */
        Big_Yaw_Control_Stop(Big_Yaw_Block_Motor_Feedback);
        return;
    }

    /* [大YAW调试版直接使能 2026-08-03]
     * 修改：关键输入有效后直接进入ENABLING，每100ms发送一次零速度Enter；
     * 不再使用HOLD专用门、500ms超时锁存和100ms零速保持，收到新鲜0x31/ENABLE后立即进入ACTIVE。 */
    BoardLink_Big_Yaw_Control_Prearm_Ready = true;
    if ((BoardLink_Big_Yaw_Control_State == Big_Yaw_Control_State_ACTIVE) &&
        (!BoardLink_Big_Yaw_Motor_Feedback_Online ||
         (motor_control_status != Motor_DM_Control_Status_ENABLE)))
    {
        /* [大YAW ACTIVE反馈丢失底线 2026-08-03]
         * 保留：正式发送过速度后若0x31掉线或退出ENABLE，本周期必须先清零并Exit，不能直接用旧状态重发Enter。 */
        Big_Yaw_Control_Stop(Big_Yaw_Block_Motor_Feedback);
        return;
    }
    if (!BoardLink_Big_Yaw_Motor_Feedback_Online ||
        (motor_control_status != Motor_DM_Control_Status_ENABLE))
    {
        const bool first_enter = !Big_Yaw_Control_Enter_Sent;
        Big_Yaw_Control_Set_Block_Reason(Big_Yaw_Block_Motor_Feedback);
        BoardLink_Big_Yaw_Control_State = Big_Yaw_Control_State_ENABLING;
        BoardLink_Big_Yaw_Control_Target_Deg = BoardLink_Big_Yaw_World_Deg;
        BoardLink_Big_Yaw_Control_Error_Deg = 0.0f;
        BoardLink_Big_Yaw_Control_World_Omega_Rad_S = 0.0f;
        BoardLink_Big_Yaw_Control_Motor_Omega_Rad_S = 0.0f;
        BoardLink_Big_Yaw_Spin_Feedforward_Target_Rad_S = 0.0f;
        BoardLink_Big_Yaw_Spin_Feedforward_Rad_S = 0.0f;
        BoardLink_Big_Yaw_Motor_Rate_Saturated = false;
        BoardLink_Big_Yaw_Control_Armed = false;
        motor_yaw.Set_Control_Omega(0.0f);
        if (first_enter)
        {
            Big_Yaw_Control_State_Enter_Tick = now_tick;
            Big_Yaw_Control_Reset_PID_To_Feedback();
        }
        BoardLink_Big_Yaw_Control_Enter_Wait_Age_Ms =
            now_tick - Big_Yaw_Control_State_Enter_Tick;
        if (first_enter || ((now_tick - Big_Yaw_Control_Last_Enter_Tick) >= 100U))
        {
            motor_yaw.CAN_Send_Enter();
            Big_Yaw_Control_Last_Enter_Tick = now_tick;
            Big_Yaw_Control_Enter_Sent = true;
            ++BoardLink_Big_Yaw_Control_Enter_Count;
        }
        return;
    }

    /* [大YAW抖动隔离 2026-09-21]
     * 删除仅为转速补偿设置的“两路接收时差”停机门控：本版不再使用该估计驱动电机。
     * 前面的遥控/板间命令、IMU、电机反馈在线检查及目标安全检查保持不变。 */
    const bool entering_active = BoardLink_Big_Yaw_Control_State != Big_Yaw_Control_State_ACTIVE;
    if (entering_active)
    {
        /* [大YAW ACTIVE首周期无扰同步 2026-08-03]
         * [2026-09-21] 同步PID目标/反馈并清积分，抑制首周期FOLLOW前馈；下方显式将首周期输出置零，避免遗留微分状态产生冲击。 */
        Big_Yaw_Control_Reset_PID_To_Feedback();
        BoardLink_Big_Yaw_Control_Target_Deg = BoardLink_Big_Yaw_World_Deg;
        BoardLink_Big_Yaw_Control_Error_Deg = 0.0f;
        BoardLink_Big_Yaw_Control_State = Big_Yaw_Control_State_ACTIVE;
        BoardLink_Big_Yaw_Control_Enter_Wait_Age_Ms = 0U;
        Big_Yaw_Control_Send_Divider = 0U;
        ++BoardLink_Big_Yaw_Control_Arm_Count;
    }
    Big_Yaw_Control_Set_Block_Reason(Big_Yaw_Block_None);

    /* [大YAW世界角闭环 2026-08-02]
     * 新增：0x313连续世界目标与0x312连续世界反馈均换算为rad进入原角度PID；FOLLOW才叠加同坐标速度前馈。
     * [2026-09-21] 恢复原世界角反馈闭环输出，最终乘MOTOR_OUTPUT_SIGN并限制关节速度，不再叠加异步速度差补偿。 */
    const float target_rad = BoardLink_Big_Yaw_Control_Target_Deg * BIG_YAW_DEG_TO_RAD_FACTOR;
    const float feedback_rad = BoardLink_Big_Yaw_Control_Feedback_Deg * BIG_YAW_DEG_TO_RAD_FACTOR;
    motor_yaw.PID_Only_Angle.Set_Target(target_rad);
    motor_yaw.PID_Only_Angle.Set_Now(feedback_rad);
    motor_yaw.PID_Only_Angle.TIM_Calculate_PeriodElapsedCallback();
    // 保持世界PID的测量历史连续，防止退出关节模式时微分跳变或残留积分。
    if (joint_mode) motor_yaw.PID_Only_Angle.Set_Integral_Error(0.0f);
    const float feedforward_rad_s =
        (!entering_active && BoardLink_Big_Yaw_Command_Mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_FOLLOW) ? // [2026-09-15] 首周期禁止旧FOLLOW前馈。
        (BoardLink_Big_Yaw_Command_Rate_Dps * BIG_YAW_DEG_TO_RAD_FACTOR) : 0.0f;
    // [2026-09-21] 首次进入ACTIVE只同步，不把PID遗留微分输出或旧前馈立即发给电机。
    float world_omega_rad_s = entering_active ? 0.0f : Big_Yaw_Clamp(
        motor_yaw.PID_Only_Angle.Get_Out() + feedforward_rad_s,
        -USER_BIG_YAW_MAX_WORLD_OMEGA_RAD_S,
        USER_BIG_YAW_MAX_WORLD_OMEGA_RAD_S);
    /* [底盘轮速反馈补偿 2026-11-22]
     * 四轮估计在本周期底盘计算入口更新；不依赖旋转指令或SPIN_CCW模式。
     * 沿用底盘->YAW轴的负号和最终电机方向，不再从目标转速猜测底盘运动。
     * 一比一直接补偿，不增加斜坡；反馈失效立即清零，原世界角闭环和安全门保持。
     * CRUISE仅预置反馈补偿状态，实际扫描输出仍由下方0.73规则覆盖。 */
    const bool wheel_feedback_valid = Robot::chassis.Chassis_Wheel_Feedback_Valid;
    BoardLink_Big_Yaw_Spin_Feedforward_Target_Rad_S = entering_active ? 0.0f :
        Big_Yaw_Velocity::Wheel_Feedforward_Target(
            wheel_feedback_valid,
            Big_Yaw_Velocity::Chassis_Command_In_Yaw_Frame(Robot::chassis.Chassis_Body_Feedback_Wz_Rad_S),
            USER_BIG_YAW_SPIN_FEEDFORWARD_GAIN,
            USER_BIG_YAW_MAX_MOTOR_OMEGA_RAD_S);
    BoardLink_Big_Yaw_Spin_Feedforward_Rad_S = Big_Yaw_Velocity::Update_Wheel_Feedforward(
        BoardLink_Big_Yaw_Spin_Feedforward_Target_Rad_S,
        wheel_feedback_valid, entering_active);
    float relative_omega_rad_s = world_omega_rad_s -
        BoardLink_Big_Yaw_Spin_Feedforward_Rad_S;
    float motor_omega_rad_s = Big_Yaw_Velocity::Motor_Command(
        world_omega_rad_s, BoardLink_Big_Yaw_Spin_Feedforward_Rad_S,
        USER_BIG_YAW_MOTOR_OUTPUT_SIGN, USER_BIG_YAW_MAX_MOTOR_OMEGA_RAD_S);
    if (joint_mode)
    {
        // 模式帧未配对、刚使能或握手时保持零关节速度，不把转向字段作为世界角速度。
        const bool run = chassis_follow && relative_hold && !entering_active &&
            Chassis_Follow_Joint.captured && BoardLink_Big_Yaw_Relative_Feedback_Valid;
        if (!run) Chassis_Follow_Joint.active = false;
        relative_omega_rad_s = run ? Chassis_Follow_Joint.Step(
            BoardLink_Big_Yaw_Relative_Angle_Rad, USER_BIG_YAW_WORLD_ANGLE_KP) : 0.0f;
        motor_omega_rad_s = Big_Yaw_Velocity::Motor_Command(relative_omega_rad_s, 0.0f,
            USER_BIG_YAW_MOTOR_OUTPUT_SIGN, USER_BIG_YAW_MAX_MOTOR_OMEGA_RAD_S);
        world_omega_rad_s = relative_omega_rad_s + (wheel_feedback_valid ?
            Big_Yaw_Velocity::Chassis_Command_In_Yaw_Frame(Robot::chassis.Chassis_Body_Feedback_Wz_Rad_S) : 0.0f);
    }
    else
    {
        Chassis_Follow_Joint.active = false;
    }
    if (!joint_mode && cruise && !entering_active)
    {
        // 底盘运动学已在本周期完成，取缩放后的执行指令，禁止再叠加世界稳向补偿。
        const float body_wz = Robot::chassis.Chassis_Body_Output_Wz_Rad_S;
        const float chassis_world = Big_Yaw_Velocity::Chassis_Command_In_Yaw_Frame(body_wz);
        relative_omega_rad_s = Big_Yaw_Velocity::Cruise_Relative_Rate(body_wz);
        motor_omega_rad_s = Big_Yaw_Velocity::Motor_Command(relative_omega_rad_s, 0.0f,
            USER_BIG_YAW_MOTOR_OUTPUT_SIGN, USER_BIG_YAW_MAX_MOTOR_OMEGA_RAD_S);
        world_omega_rad_s = relative_omega_rad_s + chassis_world;
        // 补偿状态已在上方按轮速反馈预置；不能再用巡航指令覆盖，避免视觉接管沿用指令补偿。
    }
    BoardLink_Big_Yaw_Motor_Rate_Saturated =
        std::fabs(relative_omega_rad_s) > USER_BIG_YAW_MAX_MOTOR_OMEGA_RAD_S;
    BoardLink_Big_Yaw_Control_World_Omega_Rad_S = world_omega_rad_s;
    BoardLink_Big_Yaw_Control_Motor_Omega_Rad_S = motor_omega_rad_s;
    BoardLink_Big_Yaw_Control_Output_Allowed = true;
    BoardLink_Big_Yaw_Control_Output_Active = true;
    BoardLink_Big_Yaw_Control_Armed = true;

    /* [大YAW调试版方向观测 2026-08-03]
     * 修改：保留命令与IMU角速度异号的连续毫秒诊断，但调试阶段不再由它切换复杂故障状态。
     * 本批已根据此前达到15ms的实测证据把最终电机输出符号改为-1，正常时该量应保持0。 */
    if ((std::fabs(world_omega_rad_s) >= USER_BIG_YAW_DIRECTION_CHECK_MIN_CMD_RAD_S) &&
        (std::fabs(BoardLink_Big_Yaw_Rate_Dps) >= USER_BIG_YAW_DIRECTION_CHECK_MIN_RATE_DPS) &&
        ((world_omega_rad_s * BoardLink_Big_Yaw_Rate_Dps) < 0.0f))
    {
        ++BoardLink_Big_Yaw_Control_Direction_Mismatch_Ms;
    }
    else
    {
        BoardLink_Big_Yaw_Control_Direction_Mismatch_Ms = 0U;
    }
    motor_yaw.Set_Control_Omega(motor_omega_rad_s);
    if (++Big_Yaw_Control_Send_Divider >= 5U)
    {
        Big_Yaw_Control_Send_Divider = 0U;
        motor_yaw.TIM_Send_PeriodElapsedCallback();
    }
}

/* [大YAW真实状态回传 2026-08-02]
 * 修改：0x315回传实际控制反馈、运行时安全状态和最近接受的0x313序号ACK，不再回传自增假序号。 */
static void Send_Big_Yaw_State_To_UpperBoard()
{
    Struct_BoardLink_Slave_To_Master_Big_Yaw_State state{};
    state.yaw_actual_mdeg = BoardLink_Big_Yaw_Total_Mdeg;
    state.yaw_rate_dps10 = BoardLink_Big_Yaw_Rate_Dps10;

    if (BoardLink_Big_Yaw_Imu_Online)
    {
        state.status |= BOARD_LINK_BIG_YAW_STATE_IMU_ONLINE;
    }
    if (BoardLink_Big_Yaw_Command_Online)
    {
        state.status |= BOARD_LINK_BIG_YAW_STATE_COMMAND_ONLINE;
    }
    if (BoardLink_Big_Yaw_Motor_Feedback_Online)
    {
        state.status |= BOARD_LINK_BIG_YAW_STATE_MOTOR_FEEDBACK_ONLINE;
    }
    if (BoardLink_Big_Yaw_Control_Armed)
    {
        state.status |= BOARD_LINK_BIG_YAW_STATE_ARMED;
    }
    if (BoardLink_Big_Yaw_Control_Output_Allowed)
    {
        state.status |= BOARD_LINK_BIG_YAW_STATE_OUTPUT_ALLOWED;
    }
    /* [0x315待机状态真实性 2026-08-02]
     * 修复：0x310离线/非法与明确待机都向上板报告STANDBY，阻止上板在控制链失效时继续握手。 */
    if (!BoardLink_Control_Online || (BoardLink_Control_Robot_Status == 0U))
    {
        state.status |= BOARD_LINK_BIG_YAW_STATE_STANDBY;
    }

    /* [大YAW调试状态回传精简 2026-08-03]
     * 修改：简化版不再产生锁存FAULT状态，0x315 fault位固定不置位；关键失效直接反映为armed/output清零。 */

    state.seq = BoardLink_Big_Yaw_Command_Ack_Seq;
    BoardLink_Big_Yaw_State_Actual_Mdeg = state.yaw_actual_mdeg;
    BoardLink_Big_Yaw_State_Rate_Dps10 = state.yaw_rate_dps10;
    BoardLink_Big_Yaw_State_Status = state.status;
    BoardLink_Big_Yaw_State_Seq = state.seq;
    ++BoardLink_Big_Yaw_State_Tx_Count;
    BoardLink_Big_Yaw_State_Last_Tx_Tick = HAL_GetTick();

    CAN_Send_Data(&hcan2,
                  BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_STATE,
                  reinterpret_cast<uint8_t *>(&state),
                  sizeof(state));
}

/* [16路PID观测 2026-11-02] 每50ms只采样一次，用连续四个1ms周期发送四片。
 * 优先保留CAN邮箱给电机/状态；忙时允许丢观测片，上板只接收完整同序号组。
 * 大YAW主控只有角度PID：速度目标取叠加前馈并限幅后的世界速度，反馈取同世界系IMU速度，禁止混用电机关节速度。 */
static void Send_Big_Yaw_PID_Telemetry_To_UpperBoard()
{
    static uint8_t phase = 0U;
    static uint16_t sample_seq = 0U;
    static float values[4] = {};
    static uint8_t valid = 0U;
    constexpr float PID_TELEMETRY_RAD_TO_DEG = 57.29577951308232f;
    if (++phase >= 50U) phase = 0U;
    if (phase == 1U)
    {
        ++sample_seq;
        values[0] = motor_yaw.PID_Only_Angle.Get_Target() * PID_TELEMETRY_RAD_TO_DEG;
        values[1] = motor_yaw.PID_Only_Angle.Get_Now() * PID_TELEMETRY_RAD_TO_DEG;
        values[2] = BoardLink_Big_Yaw_Control_World_Omega_Rad_S * PID_TELEMETRY_RAD_TO_DEG;
        values[3] = BoardLink_Big_Yaw_Rate_Dps;
        valid = (BoardLink_Big_Yaw_Imu_Online && std::isfinite(values[0]) &&
                 std::isfinite(values[1]) && std::isfinite(values[2]) && std::isfinite(values[3])) ? 1U : 0U;
    }
    if (phase >= 1U && phase <= 4U && HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) >= 2U)
    {
        Struct_BoardLink_Slave_To_Master_Big_Yaw_PID frame{};
        frame.index = static_cast<uint8_t>(phase - 1U);
        frame.sample_seq = sample_seq;
        frame.value = values[frame.index];
        frame.valid = valid;
        CAN_Send_Data(&hcan2, BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_BIG_YAW_PID,
                      reinterpret_cast<uint8_t *>(&frame), sizeof(frame));
    }
}

/* [底盘观测 2026-12-26] 每20ms冻结一组，phase8~13每次发一片，限制每周期的新增发送量。
 * 四轮反解为车体速度估计；目标取规划/限幅后真正进入三轴PID的值。
 * 控制和安全发送之后才调用；不足两个空邮箱则丢片，不等待，上板拒绝不完整组。 */
static void Send_Chassis_Twist_Telemetry_To_UpperBoard()
{
    static uint8_t phase = 0U;
    static uint16_t sample_seq = 0U;
    static float values[6] = {};
    static uint8_t valid = 0U;
    if (++phase >= 20U) phase = 0U;
    if (phase == 8U)
    {
        ++sample_seq;
        values[0] = Robot::chassis.Chassis_Body_Output_Forward_Mps;
        values[1] = Robot::chassis.Chassis_Body_Feedback_Forward_Mps;
        values[2] = Robot::chassis.Chassis_Body_Output_Left_Mps;
        values[3] = Robot::chassis.Chassis_Body_Feedback_Left_Mps;
        values[4] = Robot::chassis.Chassis_Body_Output_Wz_Rad_S;
        values[5] = Robot::chassis.Chassis_Body_Feedback_Wz_Rad_S;
        valid = Robot::chassis.Chassis_Wheel_Feedback_Valid ? 1U : 0U;
        for (uint8_t i = 0U; i < 6U; ++i)
            if (!std::isfinite(values[i])) valid = 0U;
    }
    if (phase >= 8U && phase <= 13U && HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) >= 2U)
    {
        Struct_BoardLink_Slave_To_Master_Chassis_Twist frame{};
        frame.index = static_cast<uint8_t>(phase - 8U);
        frame.sample_seq = sample_seq;
        frame.value = values[frame.index];
        frame.valid = valid;
        CAN_Send_Data(&hcan2, BOARD_LINK_CAN_ID_SLAVE_TO_MASTER_CHASSIS_TWIST,
                      reinterpret_cast<uint8_t *>(&frame), sizeof(frame));
    }
}

// LOW 板 BMI088 每 1 ms 更新一次。保留两次成功提交 DMA 之间的水平峰值。
static void Send_Chassis_UART1_Telemetry()
{
    using namespace Chassis_UART1_Telemetry;
    static float peak_sq = 0.0f;
    static uint32_t last_attempt_tick = 0U;
    const auto &imu = Robot::chassis.m_IMU_Board;
    const float *body = imu.Get_MotionAccel_b();  // 板轴，已去重力并低通，m/s²
    const float *nav = imu.Get_MotionAccel_n();   // 导航系，取水平面投影
    const float horizontal_sq = nav[0] * nav[0] + nav[1] * nav[1];
    const float norm = imu.Get_AccelNorm();
    const bool valid = norm > 0.0f && std::isfinite(norm) && std::isfinite(horizontal_sq)
                    && std::isfinite(body[0]) && std::isfinite(body[1]) && std::isfinite(body[2]);
    if (valid && horizontal_sq > peak_sq) peak_sq = horizontal_sq;

    const uint32_t now = HAL_GetTick();
    if (static_cast<uint32_t>(now - last_attempt_tick) < Period_Ms) return;
    last_attempt_tick = now;
    if (huart1.gState != HAL_UART_STATE_READY) return;

    Frame frame{};
    for (unsigned i = 0; i < 3U; ++i) frame.values[i] = valid ? body[i] : Invalid();
    frame.values[3] = valid ? std::sqrt(horizontal_sq) : Invalid();
    frame.values[4] = valid ? std::sqrt(peak_sq) : Invalid();

    // CH6..9 指令电流(A)，CH10..13 反馈电流(A)，CH14..17 减速后轮轴角速度(rad/s)。
    // 每组都按 201、203、202、204 排列。指令取本周期限流后的分配结果。
    Class_Motor_DJI_C620 *const wheels[4] = {&motor_x_p, &motor_x_m, &motor_y_p, &motor_y_m};
    for (unsigned i = 0; i < 4U; ++i)
        frame.values[5U + i] = Robot::chassis.Chassis_Wheel_Command_Current_A[i];

    // 只在复制 CAN1 反馈时屏蔽中断，防止同一轮的电流与转速来自不同帧。
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    frame.timestamp_ms = HAL_GetTick();
    for (uint8_t i = 0; i < 4U; ++i) {
        const bool fresh = Robot::chassis.Wheel_Feedback_Fresh(i, frame.timestamp_ms);
        frame.values[9U + i] = fresh ? wheels[i]->Get_Now_Current() : Invalid();
        frame.values[13U + i] = fresh ? wheels[i]->Get_Now_Omega() : Invalid();
    }
    __set_PRIMASK(mask);

    static char line[Line_Capacity];
    const uint16_t length = Encode(line, sizeof(line), frame);
    if (length != 0U && UART_Send_Data(&huart1, reinterpret_cast<uint8_t *>(line), length) == HAL_OK)
        peak_sq = 0.0f;
}

volatile float debug_left_x = 0;
volatile float debug_left_y = 0;
/* [S1上档逆时针自转 2026-09-13]
 * 修改：旧Reserved_Right_X诊断改为底盘模式；非法模式单独计数并撤销控制权限。 */
volatile uint8_t BoardLink_Control_Chassis_Mode = BoardLink_Chassis_Mode_MANUAL;
volatile uint32_t BoardLink_Control_Invalid_Mode_Count = 0U;
volatile uint32_t BoardLink_Control_Rx_Count = 0U;
volatile uint32_t BoardLink_Control_Invalid_Dlc_Count = 0U;
/* [0x310控制链安全监测 2026-08-02]
 * 新增：保存唯一整机状态、最近接收时刻、帧龄和语义合法性；供大YAW安全门直接使用。 */
volatile uint8_t BoardLink_Control_Robot_Status = 0U;
volatile uint32_t BoardLink_Control_Last_Rx_Tick = 0U;
volatile uint32_t BoardLink_Control_Age_Ms = 0xFFFFFFFFU;
volatile uint32_t BoardLink_Control_Invalid_Status_Count = 0U;
volatile bool BoardLink_Control_Last_Frame_Valid = false;
volatile bool BoardLink_Control_Online = false;


Chassis Robot::chassis;
Class_DR16 Robot::dr16;
Class_Referee Robot::referee;
NavigationHandler Robot::navigation;

bool flag_1ms = false;
bool flag_1500ms = false;

extern bool init_finished;

bool readFlag(bool& flag) {
    bool flagTemp = flag;
    flag = false;
    return flagTemp;
}


void HAL_SYSTICK_Callback(void) {
	flag_1ms = true;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
    //Robot::chassis.m_IMU_Board.mag.EXTI_Callback(GPIO_Pin);
}

void Robot::init(){

    UART_Init(&huart1, Debug_USART1_Callback, 512);

    CAN_Init(&hcan1, Device_CAN1_Callback);
    CAN_Init(&hcan2, Device_CAN2_Callback);

    TIM_Init(&htim3, TIM_100ms_PeriodElapsedCallback);
	TIM_Init(&htim2, TIM_500us_PeriodElapsedCallback);

    UART_Init(&huart3, DR16_UART3_Callback, 18);
    dr16.Init(&huart3);
    //LOG_INFO("遥控器初始化完成");

    // [2026-12-13] 由整车三轴PID统一分配电流，软件驱动不再运行四个单轮速度PID。
    motor_x_p.Init(&hcan1, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_CURRENT);
    motor_x_m.Init(&hcan1, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_CURRENT);
    motor_y_p.Init(&hcan1, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_CURRENT);
    motor_y_m.Init(&hcan1, Motor_DJI_ID_0x204, Motor_DJI_Control_Method_CURRENT);
    //LOG_INFO("底盘电机初始化完成");
	/* [2026-11-04] 轨迹速度前馈+世界角误差纠偏；保留原输出方向、协议和硬限幅。 */
	motor_yaw.PID_Only_Angle.Init(USER_BIG_YAW_WORLD_ANGLE_KP,
	                              USER_BIG_YAW_WORLD_ANGLE_KI,
	                              USER_BIG_YAW_WORLD_ANGLE_KD, 0.0f,
	                              0.0f, USER_BIG_YAW_MAX_WORLD_OMEGA_RAD_S,
	                              0.001f, 0.0f, 0.0f, 0.0f, 0.0f,
	                              PID_D_First_ENABLE);
	motor_yaw.Init(&hcan2, 0x31, 0x03, Motor_DM_Control_Method_NORMAL_OMEGA);
	/* [双YAW安全基线 2026-08-01]
	 * 修改：默认不再在每次开机写入达妙电机零点；只有显式打开校准开关时才允许保存。 */
#if USER_BIG_YAW_ENABLE_SAVE_ZERO_ON_BOOT
	motor_yaw.CAN_Send_Save_Zero();
#endif
	/* [大YAW开机无条件安全失能 2026-08-02]
	 * 修改：无论闭环总开关为何值，初始化结束都先发送0速度和Exit；只有后续状态机完成全部握手才显式Enter。 */
	motor_yaw.Set_Control_Omega(0.0f);
	motor_yaw.CAN_Send_Exit();
	/* [大YAW开机Exit可追踪 2026-08-02]
	 * 新增：记录初始化Exit时刻，后续阻断态补发逻辑以此为50ms节流基准。 */
	BoardLink_Big_Yaw_Control_Last_Exit_Tick = HAL_GetTick();
	//LOG_INFO("大yaw电机初始化完成");
	
	
    SPI_Init(&hspi1, IMU_SPI1_Callback);
    //I2C_Init(&hi2c3, IST_I2C3_Callback, IST_I2C3_Error_Callback);
	
    chassis.chassis_init(motor_x_p, motor_x_m, motor_y_p, motor_y_m, motor_yaw);
	chassis.m_IMU_Board.Init(&hspi1);
    //LOG_INFO("底盘初始化完成");

    UART_Init(&huart6, Referee_USART2_Callback, 512);
    referee.Init(&huart6);
    //LOG_INFO("裁判系统初始化完成");

    navigation.Init(&chassis, &referee);

    HAL_TIM_Base_Start_IT(&htim3);
	HAL_TIM_Base_Start_IT(&htim2);
	//HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
}

void Robot::loop(){
    if (readFlag(flag_1ms)) {
        TIM_1ms_Calculate_PeriodElapsedCallback();
        TIM_1ms_CAN_PeriodElapsedCallback();
    }
}

void Robot::TIM_500us_PeriodElapsedCallback(){
}

void Robot::TIM_1ms_Calculate_PeriodElapsedCallback(){
	/* [双YAW反馈链 2026-08-01]
	 * 新增：50ms超时在线判断；板间帧在线与外置IMU有效状态同时满足才置true。 */
	if (BoardLink_Big_Yaw_Imu_Last_Rx_Tick == 0U)
	{
		BoardLink_Big_Yaw_Imu_Age_Ms = 0xFFFFFFFFU;
		BoardLink_Big_Yaw_Imu_Online = false;
	}
	else
	{
		BoardLink_Big_Yaw_Imu_Age_Ms = HAL_GetTick() - BoardLink_Big_Yaw_Imu_Last_Rx_Tick;
		BoardLink_Big_Yaw_Imu_Online = (BoardLink_Big_Yaw_Imu_Age_Ms <= 50U) &&
		    ((BoardLink_Big_Yaw_Imu_Status & 0x0FU) == 0x0FU) &&
		    BoardLink_Big_Yaw_Startup_Zero_Valid &&
		    (BoardLink_Big_Yaw_Coordinate_Epoch != 0U) &&
		    (BoardLink_Big_Yaw_Coordinate_Stable_Frame_Count >= BIG_YAW_LINK_STABLE_FRAME_REQUIRED);
	}

	/* [双YAW板间协议 2026-08-01]
	 * 新增：0x313命令和0x31电机反馈分别做50ms超时；命令在线只表示数据新鲜且mode合法，不代表允许输出。 */
	if (BoardLink_Big_Yaw_Command_Last_Rx_Tick == 0U)
	{
		BoardLink_Big_Yaw_Command_Age_Ms = 0xFFFFFFFFU;
		BoardLink_Big_Yaw_Command_Online = false;
	}
	else
	{
		BoardLink_Big_Yaw_Command_Age_Ms = HAL_GetTick() - BoardLink_Big_Yaw_Command_Last_Rx_Tick;
		BoardLink_Big_Yaw_Command_Online = (BoardLink_Big_Yaw_Command_Age_Ms <= 50U) &&
		    BoardLink_Big_Yaw_Command_Last_Frame_Valid &&
		    (BoardLink_Big_Yaw_Command_Stable_Frame_Count >= BIG_YAW_LINK_STABLE_FRAME_REQUIRED);
	}

	if (BoardLink_Big_Yaw_Motor_Feedback_Last_Rx_Tick == 0U)
	{
		BoardLink_Big_Yaw_Motor_Feedback_Age_Ms = 0xFFFFFFFFU;
		BoardLink_Big_Yaw_Motor_Feedback_Online = false;
	}
	else
	{
		BoardLink_Big_Yaw_Motor_Feedback_Age_Ms = HAL_GetTick() - BoardLink_Big_Yaw_Motor_Feedback_Last_Rx_Tick;
		BoardLink_Big_Yaw_Motor_Feedback_Online = BoardLink_Big_Yaw_Motor_Feedback_Age_Ms <= 50U;
	}

	/* [0x310控制链超时保护 2026-08-02]
	 * 新增：每1ms计算整机控制帧在线状态；超过50ms或最近状态非法时，大YAW在本周期立即进入Exit阻断。 */
	if (BoardLink_Control_Last_Rx_Tick == 0U)
	{
		BoardLink_Control_Age_Ms = 0xFFFFFFFFU;
		BoardLink_Control_Online = false;
	}
	else
	{
		BoardLink_Control_Age_Ms = HAL_GetTick() - BoardLink_Control_Last_Rx_Tick;
		BoardLink_Control_Online = (BoardLink_Control_Age_Ms <= 50U) &&
		    BoardLink_Control_Last_Frame_Valid;
	}

	/* [大YAW相对底盘反馈 2026-09-07]
	 * 新增：底盘坐标旋转使用4310关节角而不是大YAW世界IMU；前者会随底盘自身旋转而变化，才能表示真实B相对C夹角。 */
	BoardLink_Big_Yaw_Relative_Feedback_Valid =
		BoardLink_Big_Yaw_Motor_Feedback_Online &&
		std::isfinite(BoardLink_Big_Yaw_Relative_Angle_Rad) &&
		std::isfinite(BoardLink_Big_Yaw_Relative_Rate_Rad_S);
    Chassis_Follow_Joint.Capture(BoardLink_Big_Yaw_Relative_Feedback_Valid,
                                 BoardLink_Big_Yaw_Relative_Angle_Rad);
    // 默认保留遥控的枪口参考：大YAW相对底盘 + 小YAW相对大YAW。
    // 同周期稍后的Update_Chassis_Command_1ms仅在选中导航时覆盖为大YAW参考。
    // 沿用原大YAW机械反馈有效条件；小YAW数据不新增停车/失能门控。
    chassis.Set_Big_Yaw_Frame_Feedback(
        Wrap_Rad_To_Pi(BoardLink_Big_Yaw_Relative_Angle_Rad + BoardLink_Small_Yaw_Relative_Angle_Rad),
        BoardLink_Big_Yaw_Relative_Rate_Rad_S + BoardLink_Small_Yaw_Relative_Rate_Rad_S,
        BoardLink_Big_Yaw_Relative_Feedback_Valid);
	/* [底盘转速诊断 2026-09-21]
	 * 保留原估计与接收时差监测，便于确认静止底盘时的动态误估计；不再参与输出或使能门控。
	 * 接收时刻接近不等于传感器采样时刻/滤波延迟一致，Valid不能证明此估计适合闭环补偿。 */
	const bool rate_was_valid = BoardLink_Big_Yaw_Chassis_Rate_Valid;
	BoardLink_Big_Yaw_Rate_Pair_Skew_Ms = static_cast<int32_t>(
		BoardLink_Big_Yaw_Imu_Last_Rx_Tick - BoardLink_Big_Yaw_Motor_Feedback_Last_Rx_Tick);
	BoardLink_Big_Yaw_Chassis_Rate_Valid = BoardLink_Big_Yaw_Imu_Online &&
		BoardLink_Big_Yaw_Relative_Feedback_Valid && std::isfinite(BoardLink_Big_Yaw_Rate_Dps) &&
		(BoardLink_Big_Yaw_Rate_Pair_Skew_Ms >= -USER_BIG_YAW_RATE_PAIR_MAX_SKEW_MS) &&
		(BoardLink_Big_Yaw_Rate_Pair_Skew_Ms <= USER_BIG_YAW_RATE_PAIR_MAX_SKEW_MS);
	if (BoardLink_Big_Yaw_Chassis_Rate_Valid)
	{
		BoardLink_Big_Yaw_Chassis_Rate_Raw_Rad_S = Big_Yaw_Velocity::Estimate_Chassis(
			BoardLink_Big_Yaw_Rate_Dps * Big_Yaw_Velocity::Deg_To_Rad,
			BoardLink_Big_Yaw_Relative_Rate_Rad_S);
		const float alpha = 0.001f / (USER_BIG_YAW_CHASSIS_RATE_FILTER_TAU_S + 0.001f);
		BoardLink_Big_Yaw_Chassis_Rate_Rad_S = rate_was_valid ?
			BoardLink_Big_Yaw_Chassis_Rate_Rad_S + alpha *
			(BoardLink_Big_Yaw_Chassis_Rate_Raw_Rad_S - BoardLink_Big_Yaw_Chassis_Rate_Rad_S) :
			BoardLink_Big_Yaw_Chassis_Rate_Raw_Rad_S;
	}
	else
	{
		BoardLink_Big_Yaw_Chassis_Rate_Rad_S = 0.0f;
		BoardLink_Big_Yaw_Chassis_Rate_Raw_Rad_S = 0.0f;
	}

	/* [底盘控制源确定性仲裁 2026-09-07]
	 * 新增：在线/待机判断完成后统一选择RC或NUC目标，再进入底盘1ms运动学。 */
	Update_Chassis_Command_1ms();
//    if ((dr16.Get_Status() != DR16_Status_ENABLE) && !navigation.GetAlive()) {
//        chassis.Set_Control_Target(0, 0, 0, true);
//    }
	//chassis.m_IMU_Board.imu.RequestAccelRead();
	//chassis.m_IMU_Board.imu.RequestGyroRead();

	/* [大YAW闭环1ms入口 2026-08-02]
	 * 新增：先完成板间/电机在线判定，再运行独占的大YAW状态机；底盘循环不再写motor_yaw。 */
    // [2026-11-22] 先更新底盘轮速估计和指令解算，再运行大YAW补偿。
    chassis.TIM_1ms_Calculate_PeriodElapsedCallback();
    Update_Big_Yaw_Control_1ms();
    
	navigation.GenerateNavStatus();
		
	static uint8_t referee_send_cnt = 0U;
	static uint8_t big_yaw_state_send_cnt = 0U;
	if (++referee_send_cnt >= 10U) {
		referee_send_cnt = 0U;
        Send_RefereeData_To_UpperBoard();
	}
	if (++big_yaw_state_send_cnt >= 5U) {
		big_yaw_state_send_cnt = 0U;
		/* [大YAW命令ACK时序 2026-08-02]
		 * 修改：0x315由10ms提高到5ms，及时确认0x313序号和armed状态，仍使用独立StdId。 */
		Send_Big_Yaw_State_To_UpperBoard();
	}
    // [16路PID观测 2026-11-02] 在原有控制和安全状态发送之后运行，只读且不等待CAN邮箱。
    Send_Big_Yaw_PID_Telemetry_To_UpperBoard();
    Send_Chassis_Twist_Telemetry_To_UpperBoard(); // [底盘观测 2026-12-26] 仅追加观测。
    Send_Chassis_UART1_Telemetry();
}

/**
 * @brief 解析完整轮电机反馈并记录帧龄，供底盘转速估算判断数据有效性。
 * @param CAN_RxMessage CAN1接收帧；只接受8字节电机反馈，短帧不刷新有效时间。
 */
void Robot::Device_CAN1_Callback(Struct_CAN_Rx_Buffer* CAN_RxMessage) {
    if(!init_finished || CAN_RxMessage->Header.DLC != 8U) return;
    switch (CAN_RxMessage->Header.StdId) {
        case (0x201): {
            motor_x_p.CAN_RxCpltCallback(CAN_RxMessage->Data);
            chassis.Notify_Wheel_Feedback(0U, HAL_GetTick());
        } break;
        case (0x203): {
            motor_x_m.CAN_RxCpltCallback(CAN_RxMessage->Data);
            chassis.Notify_Wheel_Feedback(1U, HAL_GetTick());
        } break;
        case (0x202): {
            motor_y_p.CAN_RxCpltCallback(CAN_RxMessage->Data);
            chassis.Notify_Wheel_Feedback(2U, HAL_GetTick());
        } break;
        case (0x204): {
            motor_y_m.CAN_RxCpltCallback(CAN_RxMessage->Data);
            chassis.Notify_Wheel_Feedback(3U, HAL_GetTick());
        } break;
    }
}

void Robot::Device_CAN2_Callback(Struct_CAN_Rx_Buffer* CAN_RxMessage) {
    if(!init_finished) return;
    switch (CAN_RxMessage->Header.StdId) {
		case (0x55): {
			chassis.m_IMU.CAN_RxCpltCallback(CAN_RxMessage->Data);
		} break;
		case (0x31): {
			/* [大YAW电机反馈路由 2026-08-02]
			 * 修改：解析4310的0x31反馈并统计在线状态；仅反馈本身不会Enter，输出权限完全由1ms安全状态机管理。 */
			if (CAN_RxMessage->Header.DLC == 8U)
			{
				motor_yaw.CAN_RxCpltCallback(CAN_RxMessage->Data);
				++BoardLink_Big_Yaw_Motor_Feedback_Rx_Count;
				BoardLink_Big_Yaw_Motor_Feedback_Last_Rx_Tick = HAL_GetTick();
				/* [大YAW相对底盘坐标 2026-09-07]
				 * 新增：按TAN已用关系把DM4310机械角换算为大YAW相对底盘角；零位偏差集中由宏标定。 */
				BoardLink_Big_Yaw_Motor_Raw_Angle_Rad = motor_yaw.Get_Now_Angle();
				BoardLink_Big_Yaw_Motor_Raw_Rate_Rad_S = motor_yaw.Get_Now_Omega();
				BoardLink_Big_Yaw_Relative_Angle_Rad = Wrap_Rad_To_Pi(
					USER_BIG_YAW_RELATIVE_ENCODER_SIGN *
					(BoardLink_Big_Yaw_Motor_Raw_Angle_Rad -
					 USER_BIG_YAW_CHASSIS_FORWARD_MOTOR_ANGLE_RAD));
				BoardLink_Big_Yaw_Relative_Rate_Rad_S =
					USER_BIG_YAW_RELATIVE_ENCODER_SIGN * BoardLink_Big_Yaw_Motor_Raw_Rate_Rad_S;
			}
		} break;
		
		case (BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_CONTROL): {
		/* [S1上档逆时针自转 2026-09-13]
		 * 修改：接收明确模式并校验；长度错误立即撤销有效性，1ms控制源仲裁随即停车。 */
		if (CAN_RxMessage->Header.DLC != sizeof(pkg))
		{
			++BoardLink_Control_Invalid_Dlc_Count;
			BoardLink_Control_Last_Frame_Valid = false;
			BoardLink_Control_Online = false;
			BoardLink_RC_Target_Wz_Rad_S = 0.0f;
			break;
		}
		std::memcpy(&pkg, CAN_RxMessage->Data, sizeof(pkg));
		++BoardLink_Control_Rx_Count;
		BoardLink_Control_Last_Rx_Tick = HAL_GetTick();
		// [2026-09-13] 保存模式用于CLion观察；下面校验失败时不得交给执行器。
		BoardLink_Control_Chassis_Mode = pkg.chassis_mode;

		/* [0x310状态语义校验 2026-08-02]
		 * 新增：robot_status只允许0/1/2；非法值立即按待机处理、平移清零并撤销控制链在线，禁止异常字节开放大YAW。 */
		/* [S1上档逆时针自转 2026-09-13]
		 * 新增：byte3只允许0/1/2/3，范围外立即停车；范围内无法鉴别旧协议，所以上下板必须配套更新。 */
		if (pkg.robot_status > 2U || pkg.chassis_mode > BoardLink_Chassis_Mode_CHASSIS_FOLLOW)
		{
			if (pkg.robot_status > 2U) ++BoardLink_Control_Invalid_Status_Count;
			if (pkg.chassis_mode > BoardLink_Chassis_Mode_CHASSIS_FOLLOW) ++BoardLink_Control_Invalid_Mode_Count;
			BoardLink_Control_Last_Frame_Valid = false;
			BoardLink_Control_Online = false;
			BoardLink_Control_Robot_Status = 0U;
			chassis.m_robot_status = 0U;
			debug_left_x = 0.0f;
			debug_left_y = 0.0f;
			BoardLink_RC_Target_Forward_Mps = 0.0f;
			BoardLink_RC_Target_Left_Mps = 0.0f;
			BoardLink_RC_Target_Wz_Rad_S = 0.0f; // [2026-09-13] 非法帧同时撤销旧自转量。
			break;
		}
		BoardLink_Control_Last_Frame_Valid = true;
		BoardLink_Control_Robot_Status = pkg.robot_status;

        // 0x310后四字节为小YAW机械反馈，和控制量同帧接收，无独立在线/有效位。
        BoardLink_Small_Yaw_Relative_Angle_Rad = pkg.small_yaw_relative_angle_cdeg * (PI / 18000.0f);
        BoardLink_Small_Yaw_Relative_Rate_Rad_S = pkg.small_yaw_relative_rate_mradps * 0.001f;

		/* [0x310整机状态唯一真值源 2026-08-02]
		 * 修改：chassis兼容状态与大YAW安全门共用同一个已校验byte0，避免两份状态再次分叉。 */
		chassis.m_robot_status = BoardLink_Control_Robot_Status;
			
		debug_left_x = pkg.left_x;
		debug_left_y = pkg.left_y;
			

		/* [遥控底盘双轴方向修正 2026-09-21]
		 * 根据实机“前后、左右均反”的反馈，只将RC两轴相对旧映射取反：前向=-left_y，左向=+left_x。
		 * 保留4m/s满杆量程、死区、仲裁及大YAW坐标旋转；不修改NUC的0x314方向、机械零位或自转方向。
		 * 此处是遥控映射修正，不代表机械前向零位已标定，仍需不同大YAW朝向实测确认。 */
		BoardLink_RC_Target_Forward_Mps = -pkg.left_y / 100.0f * 4.0f;
		BoardLink_RC_Target_Left_Mps = pkg.left_x / 100.0f * 4.0f;
		/* [S1上档逆时针自转 2026-09-13]
		 * 修改：byte3只缓存模式；1ms仲裁将SPIN_CCW换算为配置角速度，其余模式不产生RC自转。
		 * 右摇杆YAW和拨弹滚轮均不在此帧中，不能被误用来旋转底盘。 */
			

       } break;

		case (BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_NAV): {
			/* [NUC导航0x314接收 2026-09-07]
			 * 新增：校验DLC、坐标标志、速度范围和序号；回调仅更新缓存，1ms仲裁器决定控制权。 */
			if (CAN_RxMessage->Header.DLC != sizeof(Struct_BoardLink_Master_To_Slave_Nav))
			{
				++BoardLink_Nav_Invalid_Dlc_Count;
				BoardLink_Nav_Last_Frame_Valid = false;
				BoardLink_Nav_Link_Online = false;
				break;
			}

			Struct_BoardLink_Master_To_Slave_Nav nav_pkg{};
			std::memcpy(&nav_pkg, CAN_RxMessage->Data, sizeof(nav_pkg));
			const float forward_mps = static_cast<float>(nav_pkg.vx_mmps) * 0.001f;
			const float left_mps = static_cast<float>(nav_pkg.vy_mmps) * 0.001f;
			const float wz_rad_s = static_cast<float>(nav_pkg.vz_mradps) * 0.001f;
			const bool coordinate_valid =
				(nav_pkg.status & BOARD_LINK_NAV_BIG_YAW_FRAME) != 0U;
			const bool values_valid = std::isfinite(forward_mps) && std::isfinite(left_mps) &&
				std::isfinite(wz_rad_s) &&
				(std::fabs(forward_mps) <= BOARD_LINK_NAV_MAX_LINEAR_MPS) &&
				(std::fabs(left_mps) <= BOARD_LINK_NAV_MAX_LINEAR_MPS) &&
				(std::fabs(wz_rad_s) <= BOARD_LINK_NAV_MAX_ANGULAR_RAD_S);

			++BoardLink_Nav_Rx_Count;
			if (!coordinate_valid || !values_valid)
			{
				++BoardLink_Nav_Invalid_Value_Count;
				BoardLink_Nav_Last_Frame_Valid = false;
				BoardLink_Nav_Link_Online = false;
				break;
			}

			if (BoardLink_Nav_Last_Rx_Tick != 0U)
			{
				const uint8_t seq_delta = static_cast<uint8_t>(nav_pkg.seq - BoardLink_Nav_Seq);
				if (seq_delta != 1U)
				{
					++BoardLink_Nav_Seq_Drop_Count;
				}
			}

			BoardLink_Nav_Last_Rx_Tick = HAL_GetTick();
			BoardLink_Nav_Last_Frame_Valid = true;
			BoardLink_Nav_Status = nav_pkg.status;
			BoardLink_Nav_Seq = nav_pkg.seq;
			BoardLink_Nav_Source_Online =
				(nav_pkg.status & BOARD_LINK_NAV_SOURCE_ONLINE) != 0U;
			BoardLink_Nav_Control_Request =
				(nav_pkg.status & BOARD_LINK_NAV_CONTROL_REQUEST) != 0U;
			BoardLink_Nav_Target_Forward_Mps = forward_mps;
			BoardLink_Nav_Target_Left_Mps = left_mps;
			BoardLink_Nav_Target_Wz_Rad_S = wz_rad_s;
		} break;

		case (BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_BIG_YAW_IMU): {
			/* [大YAW启动世界零点接收 2026-08-02]
			 * 修改：解析零点有效位和坐标epoch，并检查序号与单帧角度跳变；异常会清稳定计数，1ms状态机立即失能。 */
			if (CAN_RxMessage->Header.DLC == sizeof(Struct_BoardLink_Master_To_Slave_Big_Yaw_IMU))
			{
				Struct_BoardLink_Master_To_Slave_Big_Yaw_IMU imu_pkg{};
				std::memcpy(&imu_pkg, CAN_RxMessage->Data, sizeof(imu_pkg));

				const uint8_t coordinate_epoch = static_cast<uint8_t>(
					(imu_pkg.status & BOARD_LINK_BIG_YAW_IMU_EPOCH_MASK) >> 4U);
				const bool startup_zero_valid =
					((imu_pkg.status & BOARD_LINK_BIG_YAW_IMU_STARTUP_ZERO_VALID) != 0U) &&
					(coordinate_epoch != 0U);
				const bool payload_valid =
					((imu_pkg.status & (BOARD_LINK_BIG_YAW_IMU_ONLINE |
					                    BOARD_LINK_BIG_YAW_IMU_ANGLE_VALID |
					                    BOARD_LINK_BIG_YAW_IMU_RATE_VALID)) ==
					                   (BOARD_LINK_BIG_YAW_IMU_ONLINE |
					                    BOARD_LINK_BIG_YAW_IMU_ANGLE_VALID |
					                    BOARD_LINK_BIG_YAW_IMU_RATE_VALID)) &&
					startup_zero_valid;

				bool stream_reset = false;
				if (BoardLink_Big_Yaw_Imu_Rx_Count > 0U)
				{
					const uint8_t seq_delta = static_cast<uint8_t>(imu_pkg.seq - BoardLink_Big_Yaw_Imu_Seq);
					if (seq_delta != 1U)
					{
						++BoardLink_Big_Yaw_Imu_Seq_Drop_Count;
					}
					stream_reset = (seq_delta == 0U) || (seq_delta > BIG_YAW_LINK_MAX_SEQ_DELTA);
				}
				const bool epoch_changed = Big_Yaw_IMU_Previous_Frame_Valid &&
					(coordinate_epoch != Big_Yaw_IMU_Previous_Epoch);
				if (epoch_changed || stream_reset)
				{
					BoardLink_Big_Yaw_Coordinate_Stable_Frame_Count = 0U;
					++BoardLink_Big_Yaw_Coordinate_Reset_Count;
				}

				/* [大YAW定点差分溢出修复 2026-08-02]
				 * 修复：先提升为double再相减，避免两个合法int32连续角在边界附近相减时发生有符号溢出。 */
				const float frame_jump_deg = static_cast<float>(
					(static_cast<double>(imu_pkg.yaw_total_mdeg) -
					 static_cast<double>(Big_Yaw_IMU_Previous_Total_Mdeg)) * 0.001);
				const bool jump_invalid = Big_Yaw_IMU_Previous_Frame_Valid && !epoch_changed &&
					(std::fabs(frame_jump_deg) > BIG_YAW_IMU_FRAME_JUMP_LIMIT_DEG);
				if (jump_invalid)
				{
					BoardLink_Big_Yaw_Coordinate_Stable_Frame_Count = 0U;
					++BoardLink_Big_Yaw_Imu_Jump_Reject_Count;
				}
				else if (payload_valid)
				{
					++BoardLink_Big_Yaw_Coordinate_Stable_Frame_Count;
				}
				else
				{
					BoardLink_Big_Yaw_Coordinate_Stable_Frame_Count = 0U;
				}

				++BoardLink_Big_Yaw_Imu_Rx_Count;
				BoardLink_Big_Yaw_Imu_Last_Rx_Tick = HAL_GetTick();
				BoardLink_Big_Yaw_Total_Mdeg = imu_pkg.yaw_total_mdeg;
				BoardLink_Big_Yaw_Rate_Dps10 = imu_pkg.yaw_rate_dps10;
				BoardLink_Big_Yaw_Imu_Status = imu_pkg.status;
				BoardLink_Big_Yaw_Imu_Seq = imu_pkg.seq;
				BoardLink_Big_Yaw_World_Deg = static_cast<float>(imu_pkg.yaw_total_mdeg) * 0.001f;
				BoardLink_Big_Yaw_Rate_Dps = static_cast<float>(imu_pkg.yaw_rate_dps10) * 0.1f;
				BoardLink_Big_Yaw_Coordinate_Epoch = coordinate_epoch;
				BoardLink_Big_Yaw_Startup_Zero_Valid = startup_zero_valid;
				Big_Yaw_IMU_Previous_Total_Mdeg = imu_pkg.yaw_total_mdeg;
				Big_Yaw_IMU_Previous_Epoch = coordinate_epoch;
				Big_Yaw_IMU_Previous_Frame_Valid = payload_valid;
			}
		} break;

		case (BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_BIG_YAW_COMMAND): {
			/* [大YAW正式命令接收 2026-08-02]
			 * 修改：0x313通过mode、序号、角速度和相对当前反馈的目标范围检查后才更新ACK；状态机只采用连续稳定命令。 */
			if (CAN_RxMessage->Header.DLC != sizeof(Struct_BoardLink_Master_To_Slave_Big_Yaw_Command))
			{
				++BoardLink_Big_Yaw_Command_Invalid_Count;
				BoardLink_Big_Yaw_Command_Last_Frame_Valid = false;
				break;
			}

			Struct_BoardLink_Master_To_Slave_Big_Yaw_Command command_pkg{};
			std::memcpy(&command_pkg, CAN_RxMessage->Data, sizeof(command_pkg));

			bool stream_reset = false;
			if (Big_Yaw_Command_Previous_Seq_Valid)
			{
				const uint8_t seq_delta = static_cast<uint8_t>(command_pkg.seq - BoardLink_Big_Yaw_Command_Seq);
				if (seq_delta != 1U)
				{
					++BoardLink_Big_Yaw_Command_Seq_Drop_Count;
				}
				stream_reset = (seq_delta == 0U) || (seq_delta > BIG_YAW_LINK_MAX_SEQ_DELTA);
			}

			const bool mode_valid = command_pkg.mode <= BOARD_LINK_BIG_YAW_COMMAND_MODE_RELATIVE_HOLD;
			const float command_target_deg = static_cast<float>(command_pkg.yaw_target_mdeg) * 0.001f;
			const float command_rate_dps = static_cast<float>(command_pkg.yaw_rate_dps10) * 0.1f;
			const bool rate_valid = std::fabs(command_rate_dps) <= BIG_YAW_COMMAND_RATE_LIMIT_DPS;
			const bool target_valid =
				(command_pkg.mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_DISABLED) ||
				(command_pkg.mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_CRUISE) ||
                (command_pkg.mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_RELATIVE_HOLD) ||
				!BoardLink_Big_Yaw_Startup_Zero_Valid ||
				(std::fabs(command_target_deg - BoardLink_Big_Yaw_World_Deg) <=
				 USER_BIG_YAW_MAX_TARGET_ERROR_DEG);
			const bool command_valid = mode_valid && rate_valid && target_valid;
			if (stream_reset)
			{
				BoardLink_Big_Yaw_Command_Stable_Frame_Count = 0U;
			}
			if (command_valid)
			{
				++BoardLink_Big_Yaw_Command_Stable_Frame_Count;
				BoardLink_Big_Yaw_Command_Ack_Seq = command_pkg.seq;
			}
			else
			{
				++BoardLink_Big_Yaw_Command_Invalid_Count;
				BoardLink_Big_Yaw_Command_Stable_Frame_Count = 0U;
				command_pkg.mode = BOARD_LINK_BIG_YAW_COMMAND_MODE_DISABLED;
			}

			++BoardLink_Big_Yaw_Command_Rx_Count;
			BoardLink_Big_Yaw_Command_Last_Rx_Tick = HAL_GetTick();
			BoardLink_Big_Yaw_Command_Target_Mdeg = command_pkg.yaw_target_mdeg;
			BoardLink_Big_Yaw_Command_Rate_Dps10 = command_pkg.yaw_rate_dps10;
			BoardLink_Big_Yaw_Command_Target_Deg = command_target_deg;
			// 分开缓存，防止0x313的两种速度语义在换档时混用。
            const bool relative_hold = command_pkg.mode == BOARD_LINK_BIG_YAW_COMMAND_MODE_RELATIVE_HOLD;
            BoardLink_Chassis_Follow_Turn_Rad_S = relative_hold ? command_rate_dps * Big_Yaw_Velocity::Deg_To_Rad : 0.0f;
            BoardLink_Big_Yaw_Command_Rate_Dps = relative_hold ? 0.0f : command_rate_dps;
			BoardLink_Big_Yaw_Command_Mode = command_pkg.mode;
			BoardLink_Big_Yaw_Command_Seq = command_pkg.seq;
			BoardLink_Big_Yaw_Command_Last_Frame_Valid = command_valid;
			Big_Yaw_Command_Previous_Seq_Valid = true;
		} break;
    }
}

extern void Debug_FIFO_Push(uint8_t data);

void Robot::Debug_USART1_Callback(uint8_t* Rx_Data, uint16_t Length){
    
	for (uint32_t i = 0; i < Length; i++) {
        Debug_FIFO_Push(Rx_Data[i]);
    }
}

void Robot::Referee_USART2_Callback(uint8_t* Rx_Data, uint16_t Length) {
    if(!init_finished) return;
    referee.UART_RxCpltCallback(Rx_Data, Length);
}

void Robot::IMU_SPI1_Callback(uint16_t Length){
//    if(((SPI1_Manage_Object.Now_GPIOx == chassis.m_IMU_Board.imu.m_gPort) &&
//        (SPI1_Manage_Object.Now_GPIO_Pin == chassis.m_IMU_Board.imu.m_gPin)) ||
//        ((SPI1_Manage_Object.Now_GPIOx == chassis.m_IMU_Board.imu.m_aPort) &&
//        (SPI1_Manage_Object.Now_GPIO_Pin == chassis.m_IMU_Board.imu.m_aPin))){
//        chassis.m_IMU_Board.imu.SPI_TxRxCpltCallback(Tx_Buffer, Rx_Buffer, Length);
//    }
}

//void Robot::IST_I2C3_Callback(uint16_t DevAddress, uint8_t *Tx_Buffer, uint8_t *Rx_Buffer, uint16_t Tx_Length, uint16_t Rx_Length){
//    chassis.m_IMU_Board.mag.I2C_TxRxCpltCallback(DevAddress, Tx_Buffer, Rx_Buffer, Tx_Length, Rx_Length);
//}

//void Robot::IST_I2C3_Error_Callback(uint16_t DevAddress){
//    chassis.m_IMU_Board.mag.Init(&hi2c3, GPIOG, GPIO_PIN_3, GPIOG, GPIO_PIN_6);
//}

void Robot::DR16_UART3_Callback(uint8_t* Rx_Data, uint16_t Length) {
    if(!init_finished) return;
    dr16.UART_RxCpltCallback(Rx_Data, Length);
    /* [正式双C板底盘控制权 2026-09-07]
     * 删除：下板本地DR16回调不再直接改底盘目标；正式车只采用上板0x310/0x314经1ms仲裁后的唯一命令。 */

} 

void Robot::TIM_100ms_PeriodElapsedCallback() {
    if(!init_finished) return;

    dr16.TIM_Alive_PeriodElapsedCallback();

    navigation.TIM_100ms_Callback();
	
}
