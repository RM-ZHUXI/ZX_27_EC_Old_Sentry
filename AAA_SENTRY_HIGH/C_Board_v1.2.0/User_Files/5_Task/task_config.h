/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Task_Config.h
  * @brief          : 用户任务关键开关、模式切换与调试分组配置。
  * @author         : CHAOS
  * @date           : 2026/4/20
  * @version        : v1.2
  ******************************************************************************
  * @attention      :
  * 1. 本文件只保留“关键开关 / 模式切换”。
  * 2. 调试输出细项统一放到 Task_Debug_Config.h。
  * 3. 板载 IMU 更新分频与滤波系数统一放到 mod_board_IMU_app_config.h。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef C_BOARD_TASK_CONFIG_H
#define C_BOARD_TASK_CONFIG_H

/* Includes ------------------------------------------------------------------*/
#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------
 * 一、总输出与单电机使能
 * ------------------------------ */
#define USER_TASK_ENABLE_MOTOR_OUTPUT                 1   // 总电机输出开关：0=所有电机统一关断，1=允许输出

#define USER_TASK_ENABLE_MOTOR_YAW_6020               1   // 上板有限位 YAW6020 输出使能：1=本板控制上板 YAW
#define USER_TASK_ENABLE_MOTOR_PITCH_4310             1   // PITCH4310输出使能：当前主控重点控制对象
#define USER_TASK_ENABLE_MOTOR_FRICTION_RIGHT_3508    1   // 右摩擦轮3508输出使能
#define USER_TASK_ENABLE_MOTOR_FRICTION_LEFT_3508     1   // 左摩擦轮3508输出使能
#define USER_TASK_ENABLE_MOTOR_FEEDER_2006            1   // 拨弹盘2006输出使能

/* 拨弹盘独立调试开关：
 * 1 = 允许关闭摩擦轮时单独转动拨弹盘（S档鼠标左键 / N档拨轮仍可控制拨弹）；
 * 0 = 保持发射安全联锁，摩擦轮关闭时拨弹盘强制停止。
 */
#ifndef USER_TASK_ENABLE_FEEDER_WITHOUT_FRICTION
#define USER_TASK_ENABLE_FEEDER_WITHOUT_FRICTION       0
#endif

/* ------------------------------
 * 一点五、发射机构 CAN1 ID 与 0x1FF 控制槽位
 * 说明：
 * 1) 这里统一管理左/右摩擦轮和拨弹盘的反馈 ID，避免“初始化 ID”和“回调 ID”分散写死；
 * 2) DJI C610/C620 电调反馈 ID = 0x200 + 电调 ID；
 * 3) 当前临时排障配置：左摩擦轮 ID6，拨弹盘 ID1，右摩擦轮 ID8。
 *    - C610/M2006 反馈 ID = 0x200 + 电调 ID；拨弹盘改成 ID1 后反馈为 0x201；
 *    - ID1~ID4 的控制帧使用 0x200，ID5~ID8 的控制帧使用 0x1FF；
 *    - 这版用于验证“把拨弹盘改为最高仲裁优先级后，0x201 是否能进 MCU”。
 * ------------------------------ */
#define USER_TASK_CAN1_FRICTION_LEFT_FB_ID             0x206U
#define USER_TASK_CAN1_FEEDER_FB_ID                    0x201U
#define USER_TASK_CAN1_FRICTION_RIGHT_FB_ID            0x208U
/* [双YAW改进 2026-07-31]
 * 修改：上板小YAW 6020按实物拓扑从CAN2迁移到CAN1，反馈ID保持0x205不变。
 * 新增：集中声明小YAW所在总线和0x1FF电流槽位，供初始化、接收分发和失能清零共同使用。 */
#define USER_TASK_SMALL_YAW_CAN_BUS                    1
#define USER_TASK_SMALL_YAW_FB_ID                      0x205U
#define USER_TASK_0X1FF_SMALL_YAW_SLOT                 0U
#define USER_TASK_CAN2_PITCH_FB_ID                     0x301U

#define USER_TASK_DJI_ID_FRICTION_LEFT                 Motor_DJI_ID_0x206
#define USER_TASK_DJI_ID_FEEDER_2006                   Motor_DJI_ID_0x201
#define USER_TASK_DJI_ID_FRICTION_RIGHT                Motor_DJI_ID_0x208

#define USER_TASK_CAN1_0X200_FEEDER_SLOT               0U
#define USER_TASK_CAN1_0X1FF_FRICTION_LEFT_SLOT        2U
#define USER_TASK_CAN1_0X1FF_FEEDER_OLD_SLOT           4U   // 旧 ID7 槽位，只用于清零防止残留
#define USER_TASK_CAN1_0X1FF_FRICTION_RIGHT_SLOT       6U

#if (USER_TASK_SMALL_YAW_CAN_BUS != 1) && (USER_TASK_SMALL_YAW_CAN_BUS != 2)
#error "USER_TASK_SMALL_YAW_CAN_BUS must be 1 or 2"
#endif

#if (USER_TASK_SMALL_YAW_CAN_BUS == 1) && \
    ((USER_TASK_0X1FF_SMALL_YAW_SLOT == USER_TASK_CAN1_0X1FF_FRICTION_LEFT_SLOT) || \
     (USER_TASK_0X1FF_SMALL_YAW_SLOT == USER_TASK_CAN1_0X1FF_FEEDER_OLD_SLOT) || \
     (USER_TASK_0X1FF_SMALL_YAW_SLOT == USER_TASK_CAN1_0X1FF_FRICTION_RIGHT_SLOT))
#error "Small-yaw CAN1 0x1FF slot conflicts with a booster slot"
#endif

/* ------------------------------
 * 二、云台本板职责
 * ------------------------------ */
#define USER_TASK_ENABLE_GIMBAL                       1   // 云台模块总开关
#define USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL     1   // 上板有限位 YAW 是否由本板本地闭环：1=本板负责；下板360°YAW仍由下板负责
#define USER_TASK_ENABLE_BOOSTER                      1   // 发射机构模块总开关
#define USER_TASK_ENABLE_BOARD_LINK_TX                1   // 板间下发开关：0=停止向下板发送0x310控制帧，1=允许发送

/* ------------------------------
 * 三、串口1用途切换
 * ------------------------------ */
/* 手眼标定独占 USB，仅上报 BMI088 姿态，屏蔽全部下行控制。
 * 实机采集必须退弹并停用发射机构。 */
#ifndef USER_TASK_ENABLE_VISION_CALIBRATION
#define USER_TASK_ENABLE_VISION_CALIBRATION           0
#endif
#define USER_TASK_VISION_CALIBRATION_SOURCE_BOARD     1U
#define USER_TASK_VISION_CALIBRATION_SOURCE           USER_TASK_VISION_CALIBRATION_SOURCE_BOARD
#define USER_TASK_VISION_CALIBRATION_PERIOD_MS        2U  // 目标500Hz，每次仅发最新有效样本。
// USB 工作模式只选一项。切换后重新编译，CDC 不根据收到的字节猜测协议。
#define USER_TASK_USB_MODE_NAV_V2                     0   // 仅 0x0402，17 B
#define USER_TASK_USB_MODE_AIM_SP                     1   // 原自瞄 SP，下行 29 B，上行 43 B
#define USER_TASK_USB_MODE_FUSION_V2                  2   // 0x0401 + 0x0402，V2 上行待定义
#if !defined(USER_TASK_USB_MODE) && !defined(USER_TASK_ENABLE_USB_AUTOAIM)
#define USER_TASK_USB_MODE                            USER_TASK_USB_MODE_AIM_SP  // 在此选择运行模式
#elif defined(USER_TASK_ENABLE_USB_AUTOAIM)
// 兼容旧构建参数 -DUSER_TASK_ENABLE_USB_AUTOAIM=0/1。
#if defined(USER_TASK_USB_MODE) || ((USER_TASK_ENABLE_USB_AUTOAIM != 0) && (USER_TASK_ENABLE_USB_AUTOAIM != 1))
#error "Use USER_TASK_USB_MODE alone, or the legacy USB autoaim switch (0/1)"
#elif USER_TASK_ENABLE_USB_AUTOAIM
#define USER_TASK_USB_MODE                            USER_TASK_USB_MODE_AIM_SP
#else
#define USER_TASK_USB_MODE                            USER_TASK_USB_MODE_NAV_V2
#endif
#undef USER_TASK_ENABLE_USB_AUTOAIM
#endif
#if (USER_TASK_USB_MODE != USER_TASK_USB_MODE_AIM_SP) && (USER_TASK_USB_MODE != USER_TASK_USB_MODE_NAV_V2) && (USER_TASK_USB_MODE != USER_TASK_USB_MODE_FUSION_V2)
#error "Invalid USER_TASK_USB_MODE"
#endif
#define USER_TASK_ENABLE_USB_AIM_SP                   (!USER_TASK_ENABLE_VISION_CALIBRATION && (USER_TASK_USB_MODE == USER_TASK_USB_MODE_AIM_SP))
#define USER_TASK_ENABLE_USB_FUSION                   (!USER_TASK_ENABLE_VISION_CALIBRATION && (USER_TASK_USB_MODE == USER_TASK_USB_MODE_FUSION_V2))
#define USER_TASK_ENABLE_USB_AUTOAIM                  (USER_TASK_ENABLE_USB_AIM_SP || USER_TASK_ENABLE_USB_FUSION)
#define USER_TASK_ENABLE_NUC_NAVIGATION               (!USER_TASK_ENABLE_VISION_CALIBRATION && (USER_TASK_USB_MODE != USER_TASK_USB_MODE_AIM_SP))
#define USER_TASK_USB_AUTOAIM_TIMEOUT_MS              80U
#define USER_TASK_USB_AUTOAIM_MAX_IMU_AGE_MS          6U
// 算法yaw与板载四元数yaw同向；算法pitch抬头为负，用户确认板载pitch抬头增大。
// 关系：IMU角(deg) = SIGN * 算法角(rad) * 180/pi + OFFSET_DEG。
#define USER_TASK_USB_AUTOAIM_YAW_SIGN                (1.0f)
#define USER_TASK_USB_AUTOAIM_PITCH_SIGN              (-1.0f)
#define USER_TASK_USB_AUTOAIM_YAW_OFFSET_DEG          (0.0f)
#define USER_TASK_USB_AUTOAIM_PITCH_OFFSET_DEG        (0.0f)
#define USER_TASK_VISION_CALIBRATION_MAX_AGE_MS       6U  // 姿态超过6ms不发送，不用单位四元数占位。

#define USER_TASK_UART1_MODE_PC                       0   // USART1用于上位机/自瞄通信
#define USER_TASK_UART1_MODE_DEBUG                    1   // USART1用于VOFA调试输出
// [Pitch反馈观测 2026-10-11] USART1临时用于VOFA；关闭该口视觉入口，但不占用原生USB导航。
#define USER_TASK_UART1_MODE                          USER_TASK_UART1_MODE_DEBUG
// [云台/底盘12路观测 2026-12-26] 保留Pitch流名：0~3=Pitch角/速度目标反馈，4~5=小YAW角目标反馈；
// 6~7=底盘Vx目标反馈m/s，8~9=Vy目标反馈m/s，10~11=Wz目标反馈rad/s（车体前/左/逆时针）。
#define USER_TASK_DEBUG_PITCH_FEEDBACK_ONLY           1
#define USER_TASK_ENABLE_UART1_PC                     ((USER_TASK_UART1_MODE == USER_TASK_UART1_MODE_PC) && !USER_TASK_ENABLE_VISION_CALIBRATION && !USER_TASK_ENABLE_USB_AUTOAIM)
#define USER_TASK_ENABLE_UART1_DEBUG                  (USER_TASK_UART1_MODE == USER_TASK_UART1_MODE_DEBUG)

/* 上位机 VisionToGimbal.yaw/pitch 的含义。
 * 默认按“偏差角(deg)”处理：上板有限位YAW = 当前角 + yaw，下板360°YAW = 当前连续角 + yaw，PITCH = 当前角 - pitch。
 * 若上位机直接给绝对目标角(deg)，改为 USER_TASK_PC_VISION_TARGET_MODE_ABSOLUTE_DEG。
 */
#define USER_TASK_PC_VISION_TARGET_MODE_DELTA_DEG     0
#define USER_TASK_PC_VISION_TARGET_MODE_ABSOLUTE_DEG  1
#define USER_TASK_PC_VISION_YAW_PITCH_MODE            USER_TASK_PC_VISION_TARGET_MODE_DELTA_DEG

/* NUC 导航触发自动发射：必须 NUC 在线、bool 手动开关开启、非待机、处于 NUC 自动模式且 linear_x/linear_y 存在运动指令。
 * USER_TASK_NUC_AUTO_FIRE_MANUAL_ENABLE 是独立软件开关，不由遥控器拨杆自动改写。
 */
// 旧定时逻辑只属于 USART1 PC 路径。USB 导航帧不提供任何发射权限。
#define USER_TASK_ENABLE_NUC_AUTO_FIRE                USER_TASK_ENABLE_UART1_PC
#define USER_TASK_NUC_AUTO_FIRE_MANUAL_ENABLE         0
#define USER_TASK_NUC_AUTO_FIRE_WAIT_MS               30000U
#define USER_TASK_NUC_AUTO_FIRE_DURATION_MS           2000U
#define USER_TASK_NUC_AUTO_FIRE_ONLINE_TIMEOUT_MS     300U
#define USER_TASK_NUC_AUTO_FIRE_NAV_MIN_ABS           0.01f

// 仅合法的 0x0402 刷新导航时间，超时后下板进入 NAV_WAIT。
#define USER_TASK_NUC_NAVIGATION_TIMEOUT_MS           100U
#define USER_TASK_NUC_NAVIGATION_REQUIRE_DR16_DOWN    1

/* ------------------------------
 * 四、遥控源选择
 * ------------------------------ */
#define USER_TASK_ENABLE_VT13_REMOTE                  0   // 启用 VT13 图传遥控
#define USER_TASK_ENABLE_DR16_REMOTE                  1   // 启用 DR16 遥控
// S1中档：0=原手动；1=底盘跟随，右杆横向转整车，两关节各保持本次上电夹角。
#ifndef USER_TASK_S1_MIDDLE_CHASSIS_FOLLOW
#define USER_TASK_S1_MIDDLE_CHASSIS_FOLLOW           0
#endif
#define USER_TASK_CHASSIS_FOLLOW_TURN_DPS            (300.0f) // 满杆底盘转速，左正
#define USER_TASK_CHASSIS_FOLLOW_RETURN_DPS          (60.0f) // 再进入时小YAW目标回到启动角的速率
#if USER_TASK_S1_MIDDLE_CHASSIS_FOLLOW != 0 && USER_TASK_S1_MIDDLE_CHASSIS_FOLLOW != 1
#error "S1 middle chassis follow must be 0 or 1"
#endif

/* [巡航 2026-11-21] S1上档：0=小陀螺，1=巡航；两者都保持底盘自转。
 * 算法始终识别；有效目标优先于巡航，丢目标自动重新对齐并巡航。 */
#ifndef USER_TASK_S1_UP_CRUISE
#define USER_TASK_S1_UP_CRUISE                        1  //0小陀螺，1巡航
#endif
#define USER_TASK_CRUISE_ALIGN_RATE_DPS               (200.0f)
#define USER_TASK_CRUISE_ALIGN_ERROR_DEG              (7.0f)
/* [巡航摆动轨迹 2026-11-26]
 * 扫描阶段 Pitch 只在 TOP~BOTTOM（0deg~-21deg）之间往返。
 * 小 YAW 在相对中位 ±AMPLITUDE 之间往返，但相对速率不固定，而是按“世界等速”反算：
 *   rel = 方向*WORLD_RATE - 大YAW实测世界速率
 * 大 YAW 继续世界慢转（约49deg/s）时，两段枪口世界摆动速度都等于 WORLD_RATE，
 * 不会出现一段跟着大 YAW 慢、一段逆着大 YAW 快的现象；相对速率约 37/135deg/s。
 * 平均世界转速仍由大 YAW 决定，全向覆盖周期不变。
 * 这些宏只描述目标轨迹；实际机械端点、跟踪误差和换向过冲需要实机确认。 */
#define USER_TASK_CRUISE_PITCH_RATE_DPS               (73.0f)
#define USER_TASK_CRUISE_PITCH_TOP_DEG                (0.0f)
#define USER_TASK_CRUISE_PITCH_BOTTOM_DEG             (-21.0f)
#define USER_TASK_CRUISE_SMALL_YAW_SWEEP_DEG          (37.0f) // 小 YAW 相对中位的摆动幅值，±deg。
#define USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS     (86.0f) // 枪口世界系摆动速率，deg/s；两段等速。

#define USER_TASK_DR16_DOWN_AS_KEY_MODE               0   // DR16左拨杆DOWN是否进入键鼠模式：当前关闭
/* [DR16 small-yaw direction 2026-08-01]
 * Fix: the application small-yaw coordinate is left/CCW positive, while the
 * operator expects a right stick command to turn the muzzle right. Reverse
 * only the verified DR16 yaw input here; do not change feedback/PID/output signs. */
#define USER_TASK_DR16_YAW_INPUT_SIGN                 (-1.0f)

/* ------------------------------
 * 五、云台三种控制模式（核心模式开关）
 * 说明：
 * 1) ENCODER    : 编码器反馈控制，不接任何IMU到云台反馈链；
 * 2) DM_IMU     : 云台反馈使用 DM_IMU；
 * 3) BOARD_IMU  : 云台反馈使用板载 BMI088。
 * ------------------------------ */
#define USER_TASK_GIMBAL_CTRL_MODE_ENCODER            0
#define USER_TASK_GIMBAL_CTRL_MODE_DM_IMU             1
#define USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU          2

#define USER_TASK_GIMBAL_PITCH_CTRL_MODE              USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU  // PITCH当前三模式选择

/* YAW 轴单独配置：
 * 0=外部主控/下板负责；
 * 1=本板本地编码器闭环；
 * 2=本板使用 DM_IMU 反馈；
 * 3=本板使用板载 IMU 反馈。
 */
#define USER_TASK_GIMBAL_YAW_CTRL_MODE_EXTERNAL       0
#define USER_TASK_GIMBAL_YAW_CTRL_MODE_LOCAL_ENCODER  1
#define USER_TASK_GIMBAL_YAW_CTRL_MODE_DM_IMU         2
#define USER_TASK_GIMBAL_YAW_CTRL_MODE_BOARD_IMU      3
#define USER_TASK_GIMBAL_YAW_CTRL_MODE                USER_TASK_GIMBAL_YAW_CTRL_MODE_LOCAL_ENCODER  // 上板有限位 YAW 固定使用 6020 编码器闭环；下板真正360°YAW使用0x312发送的IMU yaw_total 控制

/* ------------------------------
 * 五点五、PITCH 角度坐标与 IMU 三点映射配置
 * 说明：
 * 1) TARGET_* 对应原控制逻辑使用的目标角坐标，不改变原控制方式；
 * 2) *_RAW_* 对应 IMU 原始/滤波后的实际角度；
 * 3) *_FB_*  对应映射后送入 PITCH 控制环的反馈角坐标；
 * 4) 建议按“最小限位 / 控制零点 / 最大限位”三点实测后直接改下面的宏。
 * ------------------------------ */
#define USER_TASK_GIMBAL_PITCH_TARGET_MIN_DEG         (-10.0f)
#define USER_TASK_GIMBAL_PITCH_TARGET_ZERO_DEG        (0.0f)   // BOARD_IMU模式：摇杆中位/控制零点=IMU pitch 0°
#define USER_TASK_GIMBAL_PITCH_TARGET_MAX_DEG         (37.0f)  // v11：机械最大39.2°，从32扩大到37留2°安全余量
#define USER_TASK_GIMBAL_PITCH_ENCODER_ZERO_DEG       (231.55f)

/* 板载 IMU -> PITCH 控制反馈坐标（三点分段线性映射，默认按当前实测值填写） */
#define USER_TASK_PITCH_BOARD_IMU_MAP_ENABLE          0       // MEKF pitch 已作为控制坐标，默认直通，不再三点重映射
// 注意：下面 RAW_* 建议对应 bmi088_ctrl 的第2个值（滤波后的 pitch）
#define USER_TASK_PITCH_BOARD_IMU_RAW_MIN_DEG         (-10.5f)
#define USER_TASK_PITCH_BOARD_IMU_RAW_ZERO_DEG        (0.0f)
#define USER_TASK_PITCH_BOARD_IMU_RAW_MAX_DEG         (42.5f)
// 下面 FB_* 对应 pitch_ctrl 的第2个值（控制器实际反馈口径）。
// 当前板载 IMU 随 PITCH 运动，先按“地面角=控制角”直通闭环；若后续三点标定不同，只改这 6 个宏。
#define USER_TASK_PITCH_BOARD_IMU_FB_MIN_DEG          (-10.5f)
#define USER_TASK_PITCH_BOARD_IMU_FB_ZERO_DEG         (0.0f)
#define USER_TASK_PITCH_BOARD_IMU_FB_MAX_DEG          (42.5f)

/* DM_IMU -> PITCH 控制反馈坐标（三点分段线性映射）
 * 默认先关闭；若后续采到 DM_IMU 在“最小/零点/最大”三点的实测值，
 * 只需要把 ENABLE 置 1 并改下面 6 个角度即可。 */
#define USER_TASK_PITCH_DM_IMU_MAP_ENABLE             0
#define USER_TASK_PITCH_DM_IMU_RAW_MIN_DEG            (-17.0f)
#define USER_TASK_PITCH_DM_IMU_RAW_ZERO_DEG           (4.0f)
#define USER_TASK_PITCH_DM_IMU_RAW_MAX_DEG            (32.0f)
#define USER_TASK_PITCH_DM_IMU_FB_MIN_DEG             (-14.90f)
#define USER_TASK_PITCH_DM_IMU_FB_ZERO_DEG            (5.27f)
#define USER_TASK_PITCH_DM_IMU_FB_MAX_DEG             (33.75f)

/* ------------------------------
 * 六、IMU 模块总开关
 * 说明：
 * 1) 板载 IMU 默认开启，便于长期稳定性测试与打印；
 * 2) DM_IMU 是否启用，由云台模式自动派生：
 *    - 只有当 PITCH 或 YAW 选择了 DM_IMU 模式时，才真正开启 DM_IMU 链路；
 *    - 编码器模式不会再“额外跑 DM_IMU 请求链路”。
 * ------------------------------ */
#define USER_TASK_ENABLE_BOARD_IMU                    1   // 板载 BMI088 模块总开关
#define USER_TASK_BOARD_IMU_AUTO_CALIBRATE            1   // 上电自动陀螺仪零偏校准
/* [双YAW改进 2026-07-31]
 * 新增：把大YAW平台外置达妙IMU从“云台轴反馈源”中解耦，并独立配置其物理CAN总线。
 * 修复：PITCH使用板载IMU且小YAW使用编码器时，旧派生条件会错误关闭外置DM-IMU链路。 */
#define USER_TASK_ENABLE_EXTERNAL_BIG_YAW_IMU          1   // 外置达妙IMU安装在大YAW平台，独立于上板小YAW/PITCH反馈源
#define USER_TASK_EXTERNAL_BIG_YAW_IMU_CAN_BUS         1   // 已确认实物接上板CAN1；只允许1或2
#define USER_TASK_ENABLE_DM_IMU                       (USER_TASK_ENABLE_EXTERNAL_BIG_YAW_IMU || (USER_TASK_GIMBAL_PITCH_CTRL_MODE == USER_TASK_GIMBAL_CTRL_MODE_DM_IMU) || (USER_TASK_GIMBAL_YAW_CTRL_MODE == USER_TASK_GIMBAL_YAW_CTRL_MODE_DM_IMU))

/* [双YAW大YAW低速闭环阶段 2026-08-02]
 * 修改：开放0x313安全握手和下板大YAW低速闭环；启动时以外置IMU首帧方向定义世界0deg。
 * 安全边界：未收到0x315的IMU/电机/armed/output/ACK确认前，上板只发当前角HOLD并保持反积分。 */
#define USER_TASK_ENABLE_DUAL_YAW_SHADOW_ALLOCATOR       1        // 1=运行双YAW分配器；保留旧宏名以避免无关接口改名。
#define USER_TASK_EXTERNAL_BIG_YAW_WORLD_SIGN            (1.0f)   // DM-IMU到世界坐标的方向符号；俯视逆时针必须为正。
#define USER_TASK_DUAL_YAW_BIG_IMU_TIMEOUT_MS             20U     // 外置大YAW IMU在线超时，单位ms。
#define USER_TASK_DUAL_YAW_BIG_IMU_JUMP_LIMIT_DEG         (20.0f) // 单个2ms周期允许的最大连续角跳变量；超出时重建坐标同步。
#define USER_TASK_DUAL_YAW_MANUAL_DEADBAND                (0.10f) // 右摇杆归一化死区；死区外重新映射到[-1,1]。
#define USER_TASK_DUAL_YAW_MANUAL_TARGET_RATE_DPS         (500.0f) // 满摇杆对应枪口世界目标角速度，单位deg/s。
#define USER_TASK_DUAL_YAW_FOLLOW_START_DEG               (52.0f) // 跟随启动阈值，单位deg；需位于回收确认区外。
/* [2026-11-06 分段速度分配] FOLLOW内17deg->0、52deg->173、73deg->371deg/s；
 * 期望速度经每周期加减速限制，禁止强制起步阶跃；同次任务固定回收侧。
 * 目标偏角17+-2deg且反馈17+-6deg持续20ms即释放任务，速度独立收尾后再发HOLD。
 * 目标已穿过15deg内边界时取消旧回收任务，避免快速反向跨过确认带后一直挂起。 */
#define USER_TASK_DUAL_YAW_BIG_TARGET_RATE_LIMIT_DPS       (371.0f) // 大YAW目标轨迹限速，deg/s
#define USER_TASK_DUAL_YAW_BIG_START_RATE_DPS              (173.0f) // 52deg处的期望速度节点；不再表示强制起步速度
#define USER_TASK_DUAL_YAW_BIG_FULL_RATE_OFFSET_DEG        (73.0f)  // 达到371deg/s期望速度的同侧偏角
#define USER_TASK_DUAL_YAW_FOLLOW_RETAIN_DEG               (17.0f)  // 期望回收偏角中心
#define USER_TASK_DUAL_YAW_BIG_ACCEL_LIMIT_DPS2            (1500.0f) // 加速初值，deg/s^2；每2ms最多增加3deg/s
#define USER_TASK_DUAL_YAW_BIG_DECEL_LIMIT_DPS2            (3000.0f) // 减速初值，deg/s^2；每2ms最多减少6deg/s
#define USER_TASK_DUAL_YAW_FOLLOW_EXIT_REQUIRED_BAND_DEG    (2.0f)   // 所需偏角同侧15..19deg确认完成
#define USER_TASK_DUAL_YAW_FOLLOW_EXIT_FEEDBACK_BAND_DEG    (6.0f)   // 实际小角同侧11..23deg，允许静差/反馈延迟
#define USER_TASK_DUAL_YAW_FOLLOW_EXIT_STABLE_CYCLES        10U      // 2ms周期，共20ms；不再等待实际大角误差或零速度
#define USER_TASK_DUAL_YAW_SMALL_RATE_FF_GAIN              (1.0f)   // 枪口目标速度-大YAW实测速度
#define USER_TASK_DUAL_YAW_SMALL_RATE_FF_LIMIT_DPS         (540.0f) // 与正常小YAW速度权限一致
#define USER_TASK_DUAL_YAW_COMMAND_ACK_MAX_LAG             3U     // 0x315命令ACK最多允许落后0x313的帧数。
#define USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE   1        // 1=统一枪口世界目标经安全握手后接管小YAW Target_Yaw。
#define USER_TASK_ENABLE_BIG_YAW_COMMAND_OUTPUT           1        // 1=允许在全部运行时安全门确认后发送HOLD/FOLLOW；不代表无条件使能电机。

#if USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE && !USER_TASK_ENABLE_DUAL_YAW_SHADOW_ALLOCATOR
#error "Small-yaw target override requires the dual-yaw allocator"
#endif

/* [大YAW命令依赖保护 2026-08-02]
 * 修改：开放输出后改为检查真实依赖，禁止绕过统一分配器或小YAW接管单独驱动大YAW。 */
#if USER_TASK_ENABLE_BIG_YAW_COMMAND_OUTPUT && (!USER_TASK_ENABLE_DUAL_YAW_SHADOW_ALLOCATOR || !USER_TASK_ENABLE_DUAL_YAW_SMALL_TARGET_OVERRIDE)
#error "Big-yaw command output requires allocator and small-yaw target override"
#endif

#if (USER_TASK_EXTERNAL_BIG_YAW_IMU_CAN_BUS != 1) && (USER_TASK_EXTERNAL_BIG_YAW_IMU_CAN_BUS != 2)
#error "USER_TASK_EXTERNAL_BIG_YAW_IMU_CAN_BUS must be 1 or 2"
#endif

/* ------------------------------
 * 七、旧代码兼容宏（请尽量不要再直接修改这里）
 * 作用：让旧控制代码继续编译，但实际模式由上面的“核心模式开关”决定。
 * ------------------------------ */
#define USER_TASK_GIMBAL_IMU_SOURCE_NONE              0
#define USER_TASK_GIMBAL_IMU_SOURCE_DM                1
#define USER_TASK_GIMBAL_IMU_SOURCE_BOARD             2

#define USER_TASK_ENABLE_GIMBAL_YAW_IMU_FEEDBACK      ((USER_TASK_GIMBAL_YAW_CTRL_MODE == USER_TASK_GIMBAL_YAW_CTRL_MODE_DM_IMU) || (USER_TASK_GIMBAL_YAW_CTRL_MODE == USER_TASK_GIMBAL_YAW_CTRL_MODE_BOARD_IMU))
#define USER_TASK_GIMBAL_YAW_IMU_SOURCE_DEFAULT       ((USER_TASK_GIMBAL_YAW_CTRL_MODE == USER_TASK_GIMBAL_YAW_CTRL_MODE_DM_IMU) ? USER_TASK_GIMBAL_IMU_SOURCE_DM : ((USER_TASK_GIMBAL_YAW_CTRL_MODE == USER_TASK_GIMBAL_YAW_CTRL_MODE_BOARD_IMU) ? USER_TASK_GIMBAL_IMU_SOURCE_BOARD : USER_TASK_GIMBAL_IMU_SOURCE_NONE))

#define USER_TASK_ENABLE_GIMBAL_PITCH_IMU_FEEDBACK    (USER_TASK_GIMBAL_PITCH_CTRL_MODE != USER_TASK_GIMBAL_CTRL_MODE_ENCODER)
#define USER_TASK_GIMBAL_PITCH_IMU_SOURCE_DEFAULT     ((USER_TASK_GIMBAL_PITCH_CTRL_MODE == USER_TASK_GIMBAL_CTRL_MODE_DM_IMU) ? USER_TASK_GIMBAL_IMU_SOURCE_DM : ((USER_TASK_GIMBAL_PITCH_CTRL_MODE == USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU) ? USER_TASK_GIMBAL_IMU_SOURCE_BOARD : USER_TASK_GIMBAL_IMU_SOURCE_NONE))

#define USER_TASK_ENABLE_GIMBAL_IMU_FEEDBACK          (USER_TASK_ENABLE_GIMBAL_YAW_IMU_FEEDBACK || USER_TASK_ENABLE_GIMBAL_PITCH_IMU_FEEDBACK)
#define USER_TASK_GIMBAL_IMU_SOURCE_DEFAULT           USER_TASK_GIMBAL_PITCH_IMU_SOURCE_DEFAULT

/* 兼容旧宏名 */
#define USER_TASK_ENABLE_PC_COMMUNICATE               USER_TASK_ENABLE_UART1_PC
#define USER_TASK_ENABLE_SERIAL_DEBUG                 USER_TASK_ENABLE_UART1_DEBUG
#define USER_TASK_GIMBAL_YAW_LOCAL_CONTROL            USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL   // 兼容旧版YAW本地控制宏名
#define USER_TASK_ENABLE_GIMBAL_AUTOAIM               ((USER_TASK_ENABLE_UART1_PC || USER_TASK_ENABLE_USB_AUTOAIM) && !USER_TASK_ENABLE_VISION_CALIBRATION && USER_TASK_ENABLE_GIMBAL_IMU_FEEDBACK) // USART1或USB自瞄链路开启且至少一轴启用IMU反馈时允许自瞄；标定禁止控制

/* 固定为 VOFA 输出。 */
#define USER_TASK_ENABLE_VOFA_DEBUG                   1   // [2026-10-11] 开启VOFA；本次Pitch专用分支使用非阻塞DMA发送。
#define USER_TASK_ENABLE_SERIAL_TEXT_DEBUG            0   // USART1 文本串口打印 pitch_imu_check

/* ------------------------------
 * 八、调试打印分组开关（USART1 = VOFA）
 * 说明：
 * 1) 这里只放“按模块/按电机/按遥控链路”的打印开关；
 * 2) 默认只打开与当前问题最相关的组：PITCH、板载IMU、VT13、板间通信；
 * 3) 上板有限位 YAW 已由本板控制；下板360°YAW只通过CAN2下发控制数据。
 * ------------------------------ */
#define USER_TASK_DEBUG_GROUP_STATE                    0   // 整机状态：待机/控制模式/保险/拨弹锁定/PITCH使能
#define USER_TASK_DEBUG_GROUP_MOTOR_ENABLE             0   // 各电机总使能状态

#define USER_TASK_DEBUG_GROUP_REMOTE_VT13_ANALOG       0   // VT13 摇杆/拨轮模拟量
#define USER_TASK_DEBUG_GROUP_REMOTE_VT13_KEYMOUSE     0   // VT13 模式开关/扳机/鼠标按键与位移
#define USER_TASK_DEBUG_GROUP_REMOTE_VT13_KEYBOARD     0   // VT13 键盘位图（WASD/Shift/Ctrl等）

#define USER_TASK_DEBUG_GROUP_REMOTE_DR16_ANALOG       0   // DR16 归一化通道
#define USER_TASK_DEBUG_GROUP_REMOTE_DR16_RAW          0   // DR16 原始值
#define USER_TASK_DEBUG_GROUP_REMOTE_DR16_DMA          0  // DR16 DMA/解析计数排障
#define USER_TASK_DEBUG_GROUP_REMOTE_DR16_WHEEL        0   // DR16 拨轮

#define USER_TASK_DEBUG_GROUP_PITCH_CTRL               0   // PITCH 控制链：目标/反馈/命令/模式
#define USER_TASK_DEBUG_GROUP_PITCH_4310               0   // PITCH 达妙4310反馈细项
#define USER_TASK_DEBUG_GROUP_YAW_6020                 0   // 上板有限位 YAW6020 本地控制细项

#define USER_TASK_DEBUG_GROUP_FRICTION_RIGHT_3508      0   // 右摩擦轮3508
#define USER_TASK_DEBUG_GROUP_FRICTION_LEFT_3508       0   // 左摩擦轮3508
#define USER_TASK_DEBUG_GROUP_FRICTION_STOP_3508       0   // 摩擦轮停转辅助排障
#define USER_TASK_DEBUG_GROUP_FEEDER_2006              0   // 拨弹盘2006

#define USER_TASK_DEBUG_GROUP_BOARD_IMU_CTRL           0   // 板载IMU滤波后控制量
#define USER_TASK_DEBUG_GROUP_BOARD_IMU_RAW            0   // 板载IMU原始加速度/角速度
#define USER_TASK_DEBUG_GROUP_BOARD_IMU_ANGLE          0   // 板载IMU姿态角
#define USER_TASK_DEBUG_GROUP_BOARD_IMU_DIAG           0   // 板载IMU在线与芯片ID：本轮用于确认自动标定/更新正常
#define USER_TASK_DEBUG_GROUP_BOARD_IMU_YAW_ANALYSIS   0   // 板载IMU YAW 漂移分析：yaw角/总角/陀螺Z轴角速度
#define USER_TASK_DEBUG_GROUP_BOARD_IMU_BIAS_TEMP      1   // 板载IMU 零偏与温度：gyro_z原始/零偏/补偿后/温度
#define USER_TASK_DEBUG_GROUP_DM_IMU                   0   // DM_IMU 角度/在线性排障
#define USER_TASK_DEBUG_GROUP_DM_IMU_DIAG              0   // DM_IMU 详细诊断

/* [双YAW改进 2026-07-31]
 * 修复旧注释：当前板间通信初始化在CAN2；调试组开关本身不改变通信逻辑。 */
#define USER_TASK_DEBUG_GROUP_BOARD_LINK_TX            0   // CAN2 板间下发：8字节紧凑控制帧
#define USER_TASK_DEBUG_GROUP_BOARD_LINK_RX            0   // CAN2 板间回传：枪口热量类数据
#define USER_TASK_DEBUG_GROUP_BOARD_LINK_DIAG          0   // CAN2 板间通信收发计数/时序
#define USER_TASK_DEBUG_GROUP_CAN_TX                   0   // 本板 CAN 发送缓存
#define USER_TASK_DEBUG_GROUP_CAN1_RX                  0   // CAN1接收分发诊断：总收包/拨弹盘0x207/左右摩擦轮/最后ID

#define USER_TASK_DEBUG_GROUP_GIMBAL_PID               0   // 云台 PID 细项
#define USER_TASK_DEBUG_GROUP_GIMBAL_HOME              0   // 云台回中/解锁细项

/* ------------------------------
 * 九、兼容旧调试宏名（尽量不要直接改这里）
 * 作用：让原有 Task_Config.cpp / 旧调试分支继续编译。
 * ------------------------------ */
#define USER_TASK_DEBUG_SHOW_YAW_6020                 USER_TASK_DEBUG_GROUP_YAW_6020
#define USER_TASK_DEBUG_SHOW_PITCH_4310               USER_TASK_DEBUG_GROUP_PITCH_CTRL
#define USER_TASK_DEBUG_SHOW_FRICTION_RIGHT_3508      USER_TASK_DEBUG_GROUP_FRICTION_RIGHT_3508
#define USER_TASK_DEBUG_SHOW_FRICTION_LEFT_3508       USER_TASK_DEBUG_GROUP_FRICTION_LEFT_3508
#define USER_TASK_DEBUG_SHOW_FRICTION_STOP_3508       USER_TASK_DEBUG_GROUP_FRICTION_STOP_3508
#define USER_TASK_DEBUG_SHOW_FEEDER_2006              USER_TASK_DEBUG_GROUP_FEEDER_2006
#define USER_TASK_DEBUG_SHOW_MOTOR_ENABLE             USER_TASK_DEBUG_GROUP_MOTOR_ENABLE
#define USER_TASK_DEBUG_SHOW_DR16                     USER_TASK_DEBUG_GROUP_REMOTE_DR16_ANALOG
#define USER_TASK_DEBUG_SHOW_DR16_RAW                 USER_TASK_DEBUG_GROUP_REMOTE_DR16_RAW
#define USER_TASK_DEBUG_SHOW_DR16_COUNT               USER_TASK_DEBUG_GROUP_REMOTE_DR16_DMA
#define USER_TASK_DEBUG_SHOW_DR16_DMA_HEX             USER_TASK_DEBUG_GROUP_REMOTE_DR16_DMA
#define USER_TASK_DEBUG_SHOW_DR16_DMA_META            USER_TASK_DEBUG_GROUP_REMOTE_DR16_DMA
#define USER_TASK_DEBUG_SHOW_DR16_WHEEL               USER_TASK_DEBUG_GROUP_REMOTE_DR16_WHEEL
#define USER_TASK_DEBUG_SHOW_DM4310_DIAG              USER_TASK_DEBUG_GROUP_PITCH_4310
#define USER_TASK_DEBUG_SHOW_CAN_TX                   USER_TASK_DEBUG_GROUP_CAN_TX
#define USER_TASK_DEBUG_SHOW_CAN1_RX                  USER_TASK_DEBUG_GROUP_CAN1_RX
#define USER_TASK_DEBUG_SHOW_BOARD_IMU_RAW            USER_TASK_DEBUG_GROUP_BOARD_IMU_RAW
#define USER_TASK_DEBUG_SHOW_BOARD_IMU_ANGLE          USER_TASK_DEBUG_GROUP_BOARD_IMU_ANGLE
#define USER_TASK_DEBUG_SHOW_BOARD_IMU_CTRL           USER_TASK_DEBUG_GROUP_BOARD_IMU_CTRL
#define USER_TASK_DEBUG_SHOW_BOARD_IMU_DIAG           USER_TASK_DEBUG_GROUP_BOARD_IMU_DIAG
#define USER_TASK_DEBUG_SHOW_BOARD_IMU_YAW_ANALYSIS   USER_TASK_DEBUG_GROUP_BOARD_IMU_YAW_ANALYSIS
#define USER_TASK_DEBUG_SHOW_BOARD_IMU_BIAS_TEMP      USER_TASK_DEBUG_GROUP_BOARD_IMU_BIAS_TEMP
#define USER_TASK_DEBUG_SHOW_IMU                      USER_TASK_DEBUG_GROUP_DM_IMU
#define USER_TASK_DEBUG_SHOW_IMU_DIAG                 USER_TASK_DEBUG_GROUP_DM_IMU_DIAG
#define USER_TASK_DEBUG_SHOW_IMU_EFFECT               USER_TASK_DEBUG_GROUP_DM_IMU_DIAG
#define USER_TASK_DEBUG_SHOW_STATE                    USER_TASK_DEBUG_GROUP_STATE
#define USER_TASK_DEBUG_SHOW_GIMBAL_PID               USER_TASK_DEBUG_GROUP_GIMBAL_PID
#define USER_TASK_DEBUG_SHOW_GIMBAL_HOME              USER_TASK_DEBUG_GROUP_GIMBAL_HOME
#define USER_TASK_DEBUG_SHOW_VT13                     0
#define USER_TASK_DEBUG_SHOW_GIMBAL_LINK              (USER_TASK_DEBUG_GROUP_BOARD_LINK_TX || USER_TASK_DEBUG_GROUP_BOARD_LINK_RX || USER_TASK_DEBUG_GROUP_BOARD_LINK_DIAG)

#define USER_TASK_DEBUG_SHOW_GIMBAL                  (USER_TASK_DEBUG_SHOW_YAW_6020 || USER_TASK_DEBUG_SHOW_PITCH_4310 || USER_TASK_DEBUG_SHOW_GIMBAL_PID || USER_TASK_DEBUG_SHOW_GIMBAL_HOME || USER_TASK_DEBUG_SHOW_GIMBAL_LINK)
#define USER_TASK_DEBUG_SHOW_BOOSTER                 (USER_TASK_DEBUG_SHOW_FRICTION_RIGHT_3508 || USER_TASK_DEBUG_SHOW_FRICTION_LEFT_3508 || USER_TASK_DEBUG_SHOW_FRICTION_STOP_3508 || USER_TASK_DEBUG_SHOW_FEEDER_2006)
#if USER_TASK_ENABLE_UART1_PC && USER_TASK_ENABLE_UART1_DEBUG
#error "USART1 cannot be used for PC auto-aim and debug at the same time."
#endif

#if (USER_TASK_GIMBAL_PITCH_CTRL_MODE == USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU || USER_TASK_GIMBAL_YAW_CTRL_MODE == USER_TASK_GIMBAL_YAW_CTRL_MODE_BOARD_IMU) && !USER_TASK_ENABLE_BOARD_IMU
#error "Board IMU feedback mode selected, but USER_TASK_ENABLE_BOARD_IMU is 0."
#endif

/**
 * @brief 初始化全部用户任务与用户模块。
 */
void Task_Init(void);

/**
 * @brief 用户主循环。
 */
void Task_Loop(void);

/**
 * @brief 在定时发送前应用单电机输出开关。
 */
void User_Task_Apply_Motor_Switches(void);

#ifdef __cplusplus
}
#endif

#endif /* C_BOARD_TASK_CONFIG_H */
