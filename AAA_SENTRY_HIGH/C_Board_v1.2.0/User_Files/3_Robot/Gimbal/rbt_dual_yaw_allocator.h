/* [双YAW大YAW低速闭环阶段 2026-08-02]
 * 修改：继续以“枪口世界YAW”为唯一目标；增加启动世界零点、0x313/0x315确认握手和大YAW命令安全门。 */
#ifndef RBT_DUAL_YAW_ALLOCATOR_H
#define RBT_DUAL_YAW_ALLOCATOR_H

#include <cstdint>
#include "rbt_yaw_limit_policy.h" // [2026-09-15] 与实际小YAW控制使用相同惯性超调判据。
#include "rbt_yaw_trapezoid_profile.h"

struct Struct_Dual_Yaw_Allocator_Input
{
    bool standby = true;                    // 整机待机标志；true时禁止积累枪口目标并取消同步。
    bool big_yaw_imu_online = false;        // 上板CAN1外置DM-IMU是否在规定超时内收到有效帧。
    bool small_yaw_feedback_ready = false;  // 小YAW 6020相对角反馈是否已经建立且未超时。
    bool small_yaw_recovery_active = false; // 小YAW是否正在执行“限位外启动自动回安全区”。
    bool small_yaw_recovery_fault = false;  // 小YAW越界恢复是否失败；失败时禁止双YAW分配。
    bool small_yaw_control_synchronized = false; // Gimbal小YAW是否已完成当前角无扰同步。
    bool small_target_override_active = false;   // Gimbal是否已实际接受并应用双YAW小目标。
    bool lower_state_online = false;        // 上板是否在50ms内收到下板0x315大YAW状态帧。
    bool lower_command_ack_recent = false;  // 0x315是否确认了最近0x313，允许最多落后配置的少量帧。
    bool big_yaw_startup_zero_valid = false; // 外置IMU本次上板启动世界零点是否已建立。

    bool chassis_follow_requested = false; // 独立手动整车转向，双关节保持开机角。
    bool cruise_requested = false; // S1上档且巡航宏=1；视觉目标始终优先。
    bool vision_target_valid = false;      // 已通过遥控使能、模式、超时和板载IMU检查。
    double vision_gun_yaw_target_deg = 0.0; // 换入本分配器启动世界系的枪口绝对目标。
    float manual_yaw_input = 0.0f;          // 右摇杆YAW归一化输入[-1,1]；左转为正、右转为负。
    double big_yaw_sensor_total_deg = 0.0;  // DM-IMU原始连续YAW，单位deg；仅用于诊断传感器原点。
    double big_yaw_startup_zero_raw_deg = 0.0; // 本次启动锁存的IMU原始零点，单位deg。
    double big_yaw_zeroed_total_deg = 0.0;  // 相对启动零点的连续角，单位deg；尚未乘世界方向符号。
    float big_yaw_zeroed_rate_dps = 0.0f;   // 与零点后连续角同源的角速度，单位deg/s；尚未乘方向符号。
    uint8_t big_yaw_coordinate_epoch = 0U;  // 本次启动坐标标识，必须与下板0x312解析结果一致。
    float small_yaw_feedback_deg = 0.0f;    // 小YAW相对机械中位角，单位deg；俯视逆时针/左转为正。

    int32_t lower_state_yaw_actual_mdeg = 0; // 下板0x315回传的连续大YAW角，单位0.001deg。
    int16_t lower_state_yaw_rate_dps10 = 0;  // 下板0x315回传的大YAW角速度，单位0.1deg/s。
    uint8_t lower_state_status = 0U;          // 下板0x315状态位：IMU/命令/电机/armed/输出/待机。
    uint8_t lower_command_ack_lag = 0xFFU;    // 当前0x313序号减去0x315 ACK序号的模256差值。
    uint32_t lower_state_age_ms = 0xFFFFFFFFU; // 最近一帧0x315距当前的时间，单位ms。
    uint32_t small_target_ack_seq = 0U;       // Gimbal已完成零电流同步的接管确认序号。
};

enum Enum_Dual_Yaw_Block_Reason : uint8_t
{
    Dual_Yaw_Block_None = 0U,           // 无阻断：全部安全前提满足，可以计算分配预览。
    Dual_Yaw_Block_Standby = 1U,        // 整机待机。
    Dual_Yaw_Block_Big_IMU = 2U,        // 外置大YAW DM-IMU离线。
    Dual_Yaw_Block_Small_Feedback = 3U, // 小YAW相对角反馈未就绪或离线。
    Dual_Yaw_Block_Small_Recovery = 4U, // 小YAW越界、正在恢复或恢复失败。
    Dual_Yaw_Block_Lower_State = 5U,    // 下板0x315状态帧离线。
    Dual_Yaw_Block_Lower_IMU = 6U,      // 下板在线，但0x315报告大YAW IMU无效。
    Dual_Yaw_Block_Nonfinite = 7U,      // 输入中出现NaN/Inf等非有限数。
    Dual_Yaw_Block_Big_IMU_Jump = 8U,   // 外置IMU连续角单周期突跳，必须重建坐标同步。
    Dual_Yaw_Block_Takeover_Sync = 9U,  // 小YAW正在执行请求/确认序号握手。
    Dual_Yaw_Block_Output_Disabled = 10U, // 对应电机输出在编译配置中保持关闭。
    Dual_Yaw_Block_World_Zero = 11U,     // 上板启动世界零点尚未建立。
    Dual_Yaw_Block_Lower_Motor = 12U,    // 下板报告大YAW电机反馈离线。
    Dual_Yaw_Block_Lower_Standby = 13U,  // 下板仍处于待机状态。
    Dual_Yaw_Block_Lower_Fault = 14U,    // 下板大YAW控制器锁存故障。
    Dual_Yaw_Block_Command_Ack = 15U,    // 下板尚未确认最近0x313或尚未armed。
};

/* [双YAW跟随触发语义 2026-08-02]
 * 新增：区分“没有跟随请求”和“枪口目标确实需要大YAW”，避免把手推反馈误认为操作者跟随命令。 */
enum Enum_Dual_Yaw_Follow_Entry_Source : uint8_t
{
    Dual_Yaw_Follow_Entry_None = 0U,           // 当前未处于跟随。
    Dual_Yaw_Follow_Entry_Target_Required = 1U // 小YAW目标需求跨过启动阈值而进入跟随。
};

enum Enum_Dual_Yaw_Cruise_State : uint8_t
{
    Dual_Yaw_Cruise_OFF = 0U,
    Dual_Yaw_Cruise_ALIGN = 1U,
    Dual_Yaw_Cruise_SCAN = 2U,
};

class Class_Dual_Yaw_Allocator
{
public:
    void Init(float small_target_min_deg, float small_target_max_deg);
    void Update(const Struct_Dual_Yaw_Allocator_Input &input);

    /* [双YAW CLion中文观测说明 2026-08-02]
     * 修改：所有公开量逐项标明物理意义、单位和用途，确保可直接加入CLion实时监测。 */
    bool Feedback_Ready = false;             // 本地分配就绪：不依赖0x315；决定能否继续积累枪口目标。
    bool Coordinate_Valid = false;           // 坐标有效：数值有限且大YAW IMU、小YAW反馈有效；不含下板在线条件。
    bool Synchronized = false;               // 枪口/大YAW目标是否已无扰同步到当前反馈。
    bool Follow_Active = false;               // 回收任务：同侧17deg附近确认20ms即退出，不等待速度归零。
    bool Small_Yaw_Target_Saturated = false;  // 小YAW预览目标是否已达到-73deg或+73deg软件边界。
    bool Small_Target_Control_Ready = false;  // 小YAW接管的本地反馈/坐标/恢复前提是否全部满足。
    bool Small_Target_Override_Requested = false; // 分配器是否已向Gimbal发出小YAW目标接管请求。
    bool Small_Target_Override_Armed = false; // 请求序号已被Gimbal确认且目标正在实际应用。
    /* [大YAW启动握手监测语义 2026-08-03]
     * 修改：明确区分“允许零速HOLD请求”和“电机反馈/armed/ACK全部确认”，避免再次把握手结果当成握手前提。 */
    bool Big_Yaw_Command_Path_Ready = false;  // HOLD前置链路就绪；不要求4310反馈、armed或输出允许。
    bool Big_Yaw_Command_Request_Allowed = false; // 输出宏开启且HOLD前置链路就绪，可以发送当前角零速度HOLD。
    bool Big_Yaw_Command_Ready = false;       // 0x315已确认电机反馈、命令、armed、输出和ACK；只有此时发送正式目标。
    bool Target_Anti_Windup_Active = false;   // 枪口目标触及“大YAW实际角+小YAW可达区”边界，正在阻止隐藏目标积压。
    bool Big_Yaw_Follow_Output_Active = false; // 0x313当前是否真正发送FOLLOW；与仅表示分配请求的Follow_Active分开。
    bool Big_Yaw_Feedback_Jump_Fault = false; // 本周期检测到外置IMU不可能的连续角突跳；下一周期重同步。
    bool Big_Yaw_IMU_Online = false;          // 上板直接接收的外置大YAW DM-IMU在线状态。
    bool Small_Yaw_Feedback_Ready = false;    // 小YAW相对角反馈就绪状态。
    bool Small_Yaw_Recovery_Active = false;   // 小YAW是否正在从限位外自动回安全区。
    bool Small_Yaw_Recovery_Fault = false;    // 小YAW自动恢复是否失败。
    // [2026-09-15] 无故障的恢复期间仅大YAW维持锁存世界角，不发送FOLLOW；不是绕过故障保护。
    bool Recovery_Hold_Active = false;
    double Recovery_Hold_Target_Deg = 0.0; // 本次恢复开始时大YAW的世界角，deg，整个恢复期间不追随反馈重写。
    bool Lower_State_Online = false;          // 下板0x315状态回传是否在线。
    bool Lower_State_IMU_Online = false;      // 0x315 status.bit0；下板是否认定大YAW IMU在线。
    bool Lower_State_Command_Online = false;  // 0x315 status.bit1；下板是否认定0x313命令在线。
    bool Lower_State_Motor_Feedback_Online = false; // 0x315 status.bit2；下板4310反馈是否在线。
    bool Lower_State_Control_Armed = false;   // 0x315 status.bit3；下板是否已完成当前角零速保持握手。
    bool Lower_State_Output_Allowed = false;  // 0x315 status.bit4；下板运行时安全门是否允许发送控制帧。
    bool Lower_State_Standby = true;          // 0x315 status.bit5；true时必须发送DISABLED。
    bool Lower_State_Control_Fault = false;   // 0x315 status.bit6；方向错误或使能超时等故障锁存。
    bool Lower_Command_Ack_Recent = false;    // 下板ACK是否位于允许序号窗口内。
    bool Big_Yaw_Startup_Zero_Valid = false;  // 上板启动方向是否已成功定义为世界0deg。

    uint8_t Block_Reason = Dual_Yaw_Block_Standby; // 当前阻断原因，取值见Enum_Dual_Yaw_Block_Reason。
    uint8_t Command_Preview_Mode = 0U;        // 内部预览模式：0=无效，1=HOLD，2=FOLLOW，3=CRUISE。
    uint8_t Command_Tx_Mode = 0U;             // 0x313实际发送模式：0=阻断，1=握手/HOLD，2=FOLLOW，3=CRUISE。
    uint8_t Big_Yaw_Command_Handshake_State = 0U; // 0=阻断/失能，1=当前角HOLD握手，2=闭环ACTIVE。
    uint8_t Big_Yaw_Coordinate_Epoch = 0U;    // 上板本次启动坐标标识；0表示零点无效。
    uint8_t Lower_Command_Ack_Lag = 0xFFU;    // 0x315 ACK落后当前0x313的帧数。
    uint8_t Lower_State_Status = 0U;          // 下板0x315原始状态字节，便于逐位排查安全门。
    uint8_t Small_Target_Control_State = 0U;  // 小YAW接管状态：0=关闭，1=阻断，2=同步握手，3=ACTIVE。
    uint8_t Small_Target_Override_Block_Reason = Dual_Yaw_Block_Output_Disabled; // 小YAW未接管原因。
    uint8_t Big_Yaw_Command_Block_Reason = Dual_Yaw_Block_Output_Disabled; // 大YAW未进入ACTIVE的原因，取值见阻断枚举。
    uint8_t Follow_Entry_Source = Dual_Yaw_Follow_Entry_None; // 跟随进入来源：0=未跟随，1=目标需求跨过启动阈值。

    uint32_t Big_Yaw_State_Age_Ms = 0xFFFFFFFFU; // 0x315帧龄，单位ms；超过50ms会使Lower_State_Online=false。
    uint32_t Synchronize_Count = 0U;          // 首次有效或故障恢复后，完成无扰目标同步的累计次数。
    uint32_t Small_Target_Takeover_Count = 0U; // Gimbal从非接管进入ACTIVE的累计次数。
    uint32_t Small_Target_Rebase_Count = 0U;   // 枪口目标因首次有效/故障恢复而重建的累计次数。
    uint32_t Target_Anti_Windup_Count = 0U;    // 进入“不可达目标反积分”状态的累计次数。
    uint32_t Big_Yaw_Feedback_Jump_Count = 0U; // 外置IMU连续角突跳的累计检测次数。
    uint32_t Follow_Enter_Count = 0U;         // 新FOLLOW任务累计次数，包含停车收尾期间的新任务。
    uint32_t Follow_Exit_Count = 0U;          // FOLLOW任务结束次数；可先进入速度收尾，再发HOLD。

    float Manual_Yaw_Input = 0.0f;            // 分配器收到的右摇杆归一化YAW输入[-1,1]。
    float Gun_Yaw_Target_Rate_Dps = 0.0f;     // 摇杆请求的枪口世界目标角速度，单位deg/s；即使触边也保留操作者请求用于诊断。
    float Gun_Yaw_Target_Applied_Rate_Dps = 0.0f; // 经过可达域限制后目标本周期实际变化率，单位deg/s；用于识别目标是否被反积分钳制。
    double Big_Yaw_Raw_Total_Deg = 0.0;       // 外置DM-IMU原始连续YAW，单位deg；保留用于判断传感器自身原点。
    double Big_Yaw_Startup_Zero_Raw_Deg = 0.0; // 本次上板启动锁存的IMU原始零点，单位deg。
    double Big_Yaw_Feedback_Total_Deg = 0.0;  // 统一符号后的大YAW平台世界连续角，单位deg。
    float Big_Yaw_Feedback_Jump_Deg = 0.0f;   // 相邻有效采样的世界连续角差，单位deg；用于发现IMU重启跳零。
    float Big_Yaw_Rate_Dps = 0.0f;            // 统一符号后的大YAW平台角速度，单位deg/s。
    float Small_Yaw_Feedback_Deg = 0.0f;      // 小YAW相对大YAW的机械角，单位deg；左正右负。
    double Gun_Yaw_Feedback_Total_Deg = 0.0;  // 枪口世界反馈=大YAW世界角+小YAW相对角，单位deg。
    double Gun_Yaw_Target_Total_Deg = 0.0;    // 操作者唯一枪口世界连续目标，单位deg；允许跨越多圈。
    double Gun_Yaw_Target_Error_Deg = 0.0;    // 枪口目标误差=枪口目标-枪口反馈，单位deg。
    double Small_Yaw_Required_Deg = 0.0;      // 保持枪口目标所需的小YAW角=枪口目标-大YAW实际角，单位deg。
    float Small_Yaw_Target_Deg = 0.0f;        // 小YAW预览目标，Small_Yaw_Required限幅到[-73,+73]deg。
    float Small_Yaw_Target_Margin_Deg = 0.0f; // 小YAW预览目标距最近±73deg边界的剩余量，单位deg。
    float Follow_Metric_Deg = 0.0f;           // 兼容监测量：等于|所需小YAW角|；正常跟随只由操作者目标需求触发。
    float Follow_Required_Metric_Deg = 0.0f;  // |枪口目标-大YAW实际角|，单位deg；用于52deg进入判据。
    float Follow_Feedback_Metric_Deg = 0.0f;  // |小YAW实际相对角|，单位deg；参与宽松回收确认和机械状态诊断。
    double Big_Yaw_Target_Total_Deg = 0.0;    // 大YAW世界连续目标预览，单位deg；HOLD锁存，FOLLOW限速推进。
    float Big_Yaw_Target_Rate_Dps = 0.0f;     // 大YAW目标轨迹角速度前馈，单位deg/s；当前最终安全限幅见task_config.h。
    double Big_Yaw_Target_Error_Deg = 0.0;    // 大YAW目标误差=大YAW目标-大YAW反馈，单位deg。
    double Big_Yaw_Command_Tx_Target_Total_Deg = 0.0; // 0x313实际发送目标；握手期强制等于当前反馈。
    float Big_Yaw_Command_Tx_Rate_Dps = 0.0f; // 0x313实际发送前馈；握手/阻断期强制为0。
    // [2026-11-04] 轨迹及小YAW补偿诊断；不改变现有20路串口顺序或CAN协议。
    double Big_Yaw_Profile_Goal_Total_Deg = 0.0;
    float Big_Yaw_Profile_Goal_Rate_Dps = 0.0f; // 分段映射产生的期望速度，未经过加减速限制。
    float Big_Yaw_Profile_Acceleration_Dps2 = 0.0f;
    float Small_Yaw_Relative_Feedforward_Dps = 0.0f;
    int8_t Follow_Direction = 0;              // 本次任务固定回收侧+1/-1；结束后才允许新任务换侧。
    uint16_t Follow_Stop_Stable_Cycles = 0U;
    bool Follow_Braking = false;             // FOLLOW任务已结束，仅执行速度收尾；归零前仍用FOLLOW报文发送前馈。
    uint8_t Follow_Exit_Reason = 0U;          // 最近结束原因：0=无/复位，1=窗口确认，2=目标穿过内边界。
    bool Big_Yaw_Profile_Fault = false;
    bool Chassis_Follow_Active = false;
    bool Startup_Small_Yaw_Valid = false;
    float Startup_Small_Yaw_Deg = 0.0f; // 仅Init清除，待机或换档不重采
    float Chassis_Turn_Dps = 0.0f;      // 只在0x313模式4传送
    uint8_t Cruise_State = Dual_Yaw_Cruise_OFF;
    double Cruise_Gun_Hold_Deg = 0.0; // 准备阶段保持当前枪口世界朝向，由大YAW追上。
    /* [巡航小YAW摆动 2026-11-26]
     * 扫描阶段小YAW目标在±幅值之间往返；相对速率按“世界等速”反算，
     * 使大YAW继续世界慢转时两段枪口世界速度一致。大YAW目标仍等于实测反馈。 */
    float Cruise_Small_Yaw_Sweep_Deg = 0.0f;      // 小YAW相对中位的摆动目标，deg；范围±USER_TASK_CRUISE_SMALL_YAW_SWEEP_DEG。
    int8_t Cruise_Small_Yaw_Direction = 1;        // 摆动方向：+1向左(角度增大)，-1向右(角度减小)。
    float Cruise_Small_Yaw_Sweep_Rate_Dps = 0.0f; // 摆动目标本周期实际变化率，deg/s；两段约37/135，不再相等。
    bool Cruise_Small_Yaw_World_Rate_Limited = false; // 配置世界摆速低于“|大YAW实测转速|+5”时被自动抬高。

    double Lower_State_Feedback_Total_Deg = 0.0; // 下板0x315回传的大YAW连续角，单位deg；当前为0x312回显。
    float Lower_State_Rate_Dps = 0.0f;           // 下板0x315回传的大YAW角速度，单位deg/s。
    double Lower_State_Echo_Error_Deg = 0.0;     // 0x315回显角-上板大YAW反馈，单位deg；只检查链路一致性。

    /* [双YAW分配器73度限位后备值同步 2026-10-31]
     * 修改：即使初始化参数异常，分配器后备可达域也与Gimbal统一为[-73,+73]deg。 */
    float Small_Yaw_Target_Min_Deg = -73.0f;  // 小YAW正常控制区下限，单位deg；不是机械硬极限。
    float Small_Yaw_Target_Max_Deg = 73.0f;   // 小YAW正常控制区上限，单位deg；不是机械硬极限。

private:
    Yaw_Trapezoid::State Big_Yaw_Profile_State;
    void Reset_Profile(double position);
    void Update_Chassis_Follow();
    void Update_Cruise(const Struct_Dual_Yaw_Allocator_Input &input);
    float Follow_Desired_Rate(float same_side_offset_deg) const;
    void Finish_Follow(uint8_t reason);
    float Clamp_Float(float value, float min_value, float max_value) const; // 有限值检查并限幅。
    float Apply_Deadband(float value, float deadband) const;                // 摇杆死区处理并重映射到[-1,1]。
    double Move_Towards(double current, double target, double step) const;  // 按单周期最大步长逼近连续目标。
    void Reset_To_Current_Feedback();                                      // 故障/待机时清旧目标并等待重新同步。
    bool Big_Yaw_Last_Sample_Valid = false;                                // 内部：是否已有可比较的上一帧IMU连续角。
    double Big_Yaw_Last_Raw_Total_Deg = 0.0;                               // 内部：上一帧IMU原始连续角，单位deg。
    bool Small_Target_Override_Armed_Last = false;                         // 内部：用于统计接管上升沿。
    bool Target_Anti_Windup_Active_Last = false;                           // 内部：用于统计反积分进入次数。
};

#endif // RBT_DUAL_YAW_ALLOCATOR_H
