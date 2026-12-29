# C_Board v1.2.0 README

> **[双 YAW 改进 2026-07-31]** 本次按正式实物与当前源码同步：外置大 YAW DM_IMU、小 YAW 6020 在 CAN1；PITCH 4310、上下板通信在 CAN2。同步当前 DR16、板载 IMU 与小 YAW 本地闭环默认配置。

## 1. 工程定位

本工程运行在 **DJI C 型开发板 / STM32F407xx** 上，是当前机器人系统中的**上板工程**。它的主要职责不是整车底盘控制，而是围绕**云台、发射机构、遥控输入、上位机通信、板间通信**完成上层控制与状态仲裁。

按当前代码默认配置，本工程的定位可以概括为：

- **云台发射上板**：负责有限位小 YAW 6020、PITCH 轴、本板发射机构、遥控模式仲裁与部分上位机交互。
- **板间通信主发送端**：通过 CAN2 将 DR16 / 上位机控制量打包发给下板。
- **裁判数据回收端**：通过 CAN2 从下板接收底盘/发射相关裁判量，再写回本板 `Referee` 对象供上层使用。
- **姿态反馈端**：板载 BMI088 当前用于 PITCH 闭环；外置 DM_IMU 独立提供大 YAW 平台世界 YAW。

当前版本的一个重要特点是：

- **有限位小 YAW 6020 由上板本地编码器闭环控制；下板 360° 大 YAW 仍由下板控制**；
- **PITCH 物理电机为 DM4310，但当前控制方式不是 MIT，而是一拖四电流控制链路**；
- **板间通信已统一收口到 `4_Interaction/ita_board_link.*`**，不再散落在 `Task_Callback.cpp` 里。

---

## 2. 当前默认功能状态（以 `User_Files/5_Task/task_config.h` 为准）

当前默认宏配置含义如下：

### 2.1 电机输出

- 总输出：`USER_TASK_ENABLE_MOTOR_OUTPUT = 1`
- YAW 6020 输出：`1`（上板有限位小 YAW）
- PITCH 4310 输出：`1`
- 右摩擦轮 3508 输出：`1`
- 左摩擦轮 3508 输出：`1`
- 拨弹盘 2006 输出：`1`

### 2.2 模块职责

- 云台模块：`USER_TASK_ENABLE_GIMBAL = 1`
- YAW 本地闭环：`USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL = 1`
- 发射机构：`USER_TASK_ENABLE_BOOSTER = 1`

### 2.3 串口用途

- 原生 USB CDC 默认使用独立 SP 自瞄。单独导航和整合模式的选择见 [USB 通信与导航](NUC_NAVIGATION_INTERFACE.md)。
- `USART1` 默认用于 VOFA 调试。
- `USART6`：当前默认 **不启用 VT13 图传遥控**。
- `USART3`：当前默认 **启用 DR16**。

### 2.4 云台反馈模式

- PITCH 控制模式：`BOARD_IMU`（板载 BMI088 反馈）
- 小 YAW 控制模式：`LOCAL_ENCODER`（6020 编码器反馈）
- 板载 IMU：开启
- 外置 DM_IMU：独立开启，作为大 YAW 平台世界 YAW 反馈，不作为小 YAW/PITCH 反馈源

这组默认配置意味着：

> 当前工程负责 **DR16 + 有限位小 YAW + PITCH + 发射机构 + 板间通信**；大 YAW 闭环仍在下板。

---

## 3. 硬件与外设映射

## 3.1 主控

- 主控板：DJI C 型开发板
- MCU：STM32F407xx
- 工程形式：STM32CubeMX + HAL + C++ 模块封装 + CLion/CMake

## 3.2 CAN 资源

### CAN1

用途：

- 发射机构电机反馈与发送
- 有限位小 YAW 6020 反馈与发送
- 外置大 YAW 平台 DM_IMU 请求与响应

CubeMX 当前配置：

- `Prescaler = 3`
- `BS1 = 8TQ`
- `BS2 = 5TQ`
- `Mode = NORMAL`

在当前 F407 常见时钟配置下，这组参数对应 **1 Mbps** 用法。

引脚：

- `PD0` -> CAN1_RX
- `PD1` -> CAN1_TX

### CAN2

用途：

- PITCH 4310 一拖四电流控制与反馈
- 上下板通信

CubeMX 当前配置同样是：

- `Prescaler = 3`
- `BS1 = 8TQ`
- `BS2 = 5TQ`
- `Mode = NORMAL`

引脚：

- `PB5` -> CAN2_RX
- `PB6` -> CAN2_TX

## 3.3 串口资源

### USART1

默认用途：

- 调试输出（VOFA / Serial_Debug）

当前配置：

- 波特率：`115200`
- TX：`PA9`
- RX：`PB7`

### USART3

默认用途：

- DR16 / DBUS

当前配置：

- 波特率：`100000`
- `8E1` / 9bit + Even Parity 接收模式
- TX：`PC10`
- RX：`PC11`

### USART6

默认用途：

- VT13 图传遥控 / 键鼠链路

当前配置：

- 波特率：`921600`
- TX：`PG14`
- RX：`PG9`

## 3.4 定时器

### TIM3

本工程的关键基准定时器。

当前 CubeMX 配置：

- `Prescaler = 167`
- `Period = 500 - 1`

在当前时钟下对应 **1 ms 周期回调**，所有任务分频都基于这一路完成。

---

## 4. 电机与反馈映射

## 4.1 云台侧（小 YAW 在 CAN1，PITCH 在 CAN2）

### YAW 轴

- 电机：DJI 6020
- 反馈 ID：`0x205`
- 发送帧与槽位：`CAN1 0x1FF [0:1]`
- 当前默认状态：**上板负责有限位小 YAW 本地编码器闭环**

### PITCH 轴

- 物理电机：DM4310
- 当前控制方式：**一拖四电流环第 1 路**
- 反馈 ID：`0x301`
- 发送帧：`CAN2 0x3FE`
- 当前默认状态：**由本板控制**

这一点是当前工程必须特别注意的地方：

> 代码里 `PITCH` 虽然还是 4310，但默认不是 MIT 命令链，而是“主控外环 + 一拖四电流输出”的结构。

## 4.2 发射机构（CAN1）

### 右摩擦轮

- 电机：DJI 3508
- 反馈 ID：`0x206`
- 发送槽位：`CAN1 0x1FF [2:3]`

### 拨弹盘

- 电机：DJI 2006
- 反馈 ID：`0x207`
- 发送槽位：`CAN1 0x1FF [4:5]`

### 左摩擦轮

- 电机：DJI 3508
- 反馈 ID：`0x208`
- 发送槽位：`CAN1 0x1FF [6:7]`

---

## 5. 目录结构与职责

```text
C_Board_v1.1/
├─ Core/                         CubeMX 生成的底层初始化
├─ Drivers/                      STM32 HAL / CMSIS
├─ User_Files/
│  ├─ 1_Middlleware/
│  │  ├─ 1_Driver/               CAN / UART / TIM / 数学基础驱动
│  │  └─ 2_Algorithm/            PID / 滤波 / CRC 等算法层
│  ├─ 2_Module/
│  │  ├─ IMU/                    DM_IMU / Board_IMU
│  │  ├─ Motor/                  DJI / DM 电机封装
│  │  ├─ Remote/                 VT13 / DR16 协议解析
│  │  ├─ Referee/                裁判系统解析与 UI
│  │  ├─ PC_Communicate/         上位机 / 自瞄通信
│  │  ├─ Serial_Debug/           文本调试
│  │  └─ Vofa/                   FireWater 调试输出
│  ├─ 3_Robot/
│  │  ├─ Gimbal/                 云台对象与控制环
│  │  └─ Booster/                发射机构对象与控制环
│  ├─ 4_Interaction/
│  │  ├─ ita_robot.*             整机状态机与任务仲裁中心
│  │  └─ ita_board_link.*        CAN2 板间通信协议封装
│  └─ 5_Task/
│     ├─ task_config.*           任务开关、初始化、主循环、调试输出
│     └─ task_callback.*         CAN 回调分发与 1ms 定时调度
├─ CMakeLists.txt
├─ CMakePresets.json
└─ README.md
```

理解这个工程最重要的主线是：

- `Task_Config.*`：决定“开哪些功能、怎么初始化、怎么调试”；
- `ita_robot.*`：决定“整机状态怎么仲裁”；
- `rbt_gimbal.* / rbt_booster.*`：决定“云台和发射怎么算”；
- `ita_board_link.*`：决定“上下板怎么通过 CAN2 交换控制与裁判数据”。

---

## 6. 启动流程

`Task_Init()` 当前执行顺序是：

1. 初始化 `CAN1`
2. 初始化 `CAN2`
3. `Class_Robot::Init()`
4. 如果 `USART1` 用作调试，则初始化 `Serial_Debug` 和 `VOFA`
5. 初始化 `TIM3` 的 1ms 回调
6. 应用电机开关保护
7. `init_finished = true`
8. `HAL_Delay(2000)`

### 6.1 `Class_Robot::Init()` 里做了什么

- 按宏初始化 VT13 / DR16 / PC 通信 / DM_IMU
- 初始化 `Board_Link`
- 初始化板载 IMU
- 初始化 `Booster`
- 初始化 `Gimbal`
- 设置云台 IMU 源和反馈使能
- 设置整机初始状态：
  - `Standby_Mode = true`
  - `Robot_Control_Flag = RC_CONTROL_MODE`
  - `Fire_Insurance = false`
  - `Shoot_Flag = SHOOT_OFF`
  - `AutoAim_Flag = false`

### 6.2 一个当前版本的关键改动

板载 IMU **不再在初始化阶段做阻塞式长延时校准**。当前做法是：

- 初始化阶段只做 `Board_IMU.Init()`；
- 后续在主循环按 `5 ms` 周期更新；
- 避免启动时卡住 VT13 / 串口接收链。

这对当前工程非常重要，因为你最近这版工程的一个核心目标就是：

> 板载 IMU 可以开着做测试，但不能因为它阻塞初始化而影响云台和遥控链路启动。

---

## 7. 固定周期调度

本工程所有调度从 `Task1ms_TIM3_Callback()` 展开。

## 7.1 1ms 基准回调

每 1ms 执行：

- 100ms / 1000ms alive 分频
- `Robot.TIM_1ms_Calculate_Callback()`
- `User_Task_Apply_Motor_Switches()`
- 发送：
  - `CAN1 0x200`
  - `CAN1 0x1FF`
  - `CAN2 0x3FE`
- 每 10ms 触发一次 `Robot.Board_Link.TIM_10ms_Send_PeriodElapsedCallback()`

## 7.2 `TIM_1ms_Calculate_Callback()` 内部分频

### 每 2ms

- 刷新自瞄缓存
- 更新云台输入
- 更新发射输入
- 处理待机与 PITCH 使能状态
- 云台计算
- 发射机构计算

### 每 5ms

- 上位机姿态输出

### 每 10ms

- 状态机仲裁（待机 / RC / KEY / 自瞄 / 火控等）

### 每 2ms（若启用 DM_IMU）

- 发送一次 `DM_IMU.Request_Euler()`

### 主循环 `Task_Loop()`

- `Robot.Loop()`
- 再次应用电机输出开关
- 调试输出（默认 50ms 一次）

---

## 8. 遥控与模式仲裁

## 8.1 遥控优先级

当前逻辑是：

1. 先看 **VT13** 是否在线；
2. 如果 VT13 不在线，再退化到 **DR16**；
3. 都不在线则整机只保留安全态逻辑。

2026-09-13按实际配置修正：当前 `VT13 = 0`、`DR16 = 1`，默认工程走 **DR16 链路**；上面的优先级仅在同时启用两种遥控源时有意义。

## 8.2 VT13 模式开关含义

在 `Status_Control()` 中：

- `C` 档：待机
- `N` 档：RC_CONTROL_MODE
- `S` 档：KEY_CONTROL_MODE

并且：

- RC 模式下：扳机控制摩擦轮保险，拨轮控制发射动作；
- KEY 模式下：鼠标左/中/右和键盘按键参与火控、自瞄和云台微调；
- 待机下会强制清空相关发射标志。

## 8.3 DR16 模式开关含义

只有在启用 DR16 且 VT13 不在线时才会生效：

2026-09-13修改：取消DR16正常档位中的整车待机，三个档位如下。

- 左拨杆 `UP`：逆时针自转；左摇杆仍可叠加平移，回中时原地转。
- 左拨杆 `MIDDLE`：手动平移，底盘角速度为零。
- 左拨杆 `DOWN` 请求 NUC 导航。单独 SP 自瞄模式和导航失联时，底盘进入 NAV_WAIT，撤销轮电流。
- 有有效目标时自瞄优先。无目标时 UP 默认巡航，MIDDLE 和 DOWN 手动云台。S2 上档关闭发射，中档仅滚轮，下档仅算法请求。
- 底盘自转速度由下板 `crt_chassis.h` 的 `USER_CHASSIS_SPIN_CCW_WZ_RAD_S` 配置。
- `Standby_Mode`及下板状态0仍用于上电尚无遥控、遥控失联和非法控制等安全失能。已收到有效遥控且S1在UP时就会请求自转，UP不再是停车档；退出自转应切MIDDLE并将左摇杆回中。
- 原靠“切UP待机”触发的小YAW故障复位不再可用；消除机械故障后可重新上电，或让遥控失联触发既有安全态再恢复。未删除云台内部保护。

上下板必须成对更新：0x310.byte3现为 `chassis_mode`，`0=手动、1=自转、2=导航`，不再是保留字节，也不是归一化Wz。下板先看同帧模式，再决定是否接受0x314，避免导航请求残留覆盖UP/MIDDLE。

新增/更新的CLion监测项：`Robot.Chassis_Control_Mode`、`BoardLink_Debug_Info.Tx_Control.chassis_mode`（上板），`BoardLink_Control_Chassis_Mode`、`BoardLink_Control_Invalid_Mode_Count`、`BoardLink_RC_Target_Wz_Rad_S`、`BoardLink_Chassis_Command_Source`、`BoardLink_Chassis_Selected_Wz_Rad_S`（下板）。下板source值4表示UP自转。既有大YAW相对角反馈失效保护仍可能使实际轮缘旋转输出归零。

---

## 9. 云台控制说明

## 9.1 YAW

当前代码对有限位小 YAW 启用本地编码器闭环。

只有同时满足：

- `USER_TASK_ENABLE_GIMBAL = 1`
- `USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL = 1`
- `USER_TASK_ENABLE_MOTOR_YAW_6020 = 1`

小 YAW 才会由本板通过 `CAN1 0x1FF [0:1]` 输出。

否则，小 YAW 只保留对象与反馈解析，不承担实际输出职责；这不改变下板 360° 大 YAW 的职责。

> **[小 YAW 机械零点与安全门控 2026-08-01]** 本批次把实测机械中位固定为应用层零点，不修改 6020 底层 `Encoder_Offset=6261`，也不修改电调参数。

小 YAW 统一使用从上方俯视“左/逆时针为正、右/顺时针为负”的相对角：

```text
small_yaw_rel_deg = Wrap_Deg(small_yaw_abs_deg - (-171.21 deg))

机械中位：abs = -171.21 deg -> rel =   0.00 deg
实测右极限：abs =  +99.50 deg -> rel = -89.29 deg
实测左极限：abs =  -81.60 deg -> rel = +89.61 deg
```

跨越绝对角 `-180 deg -> +179 deg` 时，相对角仍连续减小，不把显示包角跳变当作反向。普通目标限制在 `-37~+37 deg`，`-80~+80 deg` 保留为软件安全区。2026-09-15 修正：已同步运行时，反馈短暂超调到 `±39 deg` 内仍保留原闭环制动，目标不会放宽到39度；未同步启动仍以±37度判断。启动越过±37度或运行越过±39度、且反馈可信时进入低权限回正：同侧目标 `±35 deg`、退出阈值 `|rel|<=36 deg`、速度不超过 `30 deg/s`、电流不超过 `3000 raw`、电流每2ms最多变化 `200 raw`。0x205超过50ms未刷新或超出机械可信范围仍立即清零。

退出待机、首次反馈有效或反馈离线恢复时，先复位两级PID、同步滤波并保持一个2ms周期零电流。越界回正保留150ms惯性宽限期；之后每500ms须至少向内移动0.5度，向外偏离最佳点超过0.5度或总时长超过4s仍锁存故障。回到36度内后保持一个2ms零电流周期，再无扰交还正常目标。无故障的恢复期间，大YAW锁存恢复入口的世界角并发送HOLD，不再跟着小YAW一起失能；反馈失效、待机、恢复故障仍阻断。注意当前S1上档是自转，不是待机；清故障须真正进入待机（例如遥控器关闭并确认离线清零），不得用手推动已使能云台来解除故障。PITCH仍独立门控。

2026-09-15/16 启动与自转修正：下板将“大YAW世界速度”减去“IMU世界速度－编码器关节速度”的底盘转速估计，再乘电机方向并限制最终关节速度为3.7rad/s。板载IMU初始化改为连续100ms有效重力样本，不再要求三轴陀螺均低于3.5deg/s；无效数据不会超时放行。详细原因、全部文件改动、启动时间戳及验证见工作区 `output/gimbal_control_20260915/CHANGELOG.md`。

CLion 实时监测请直接添加以下变量，不使用函数调用：

```text
Robot.Gimbal.Small_Yaw_Encoder_Absolute_Deg
Robot.Gimbal.Small_Yaw_Encoder_Center_Deg
Robot.Gimbal.Small_Yaw_Rel_Deg
Robot.Gimbal.Small_Yaw_Mechanical_Margin_Deg
Robot.Gimbal.Small_Yaw_Safe_Margin_Deg
Robot.Gimbal.Small_Yaw_Feedback_Age_Ms
Robot.Gimbal.Small_Yaw_Zero_Valid
Robot.Gimbal.Small_Yaw_Feedback_Ready
Robot.Gimbal.Small_Yaw_Inside_Safe_Range
Robot.Gimbal.Small_Yaw_Startup_Angle_Valid
Robot.Gimbal.Small_Yaw_Control_Synchronized
Robot.Gimbal.Small_Yaw_Limit_Cutoff_Active
Robot.Gimbal.Small_Yaw_Recovery_Active
Robot.Gimbal.Small_Yaw_Recovery_Fault
Robot.Gimbal.Small_Yaw_Recovery_Fault_Code
Robot.Gimbal.Small_Yaw_Recovery_Target_Deg
Robot.Gimbal.Small_Yaw_Recovery_Age_Ms
Robot.Gimbal.Small_Yaw_Recovery_Progress_Deg
Robot.Gimbal.Target_Yaw
Robot.Gimbal.Debug_Yaw_Target_Speed
Robot.Gimbal.Debug_Yaw_Current_Command
Robot.Gimbal.Last_Yaw_Output_Current
Robot.Gimbal.Standby_Mode
```

### 9.1.1 小 YAW 线性滑模 / STA（2026-11-26）

正常闭环已从“纯 P-P 串级”切换为与 PITCH 同款的 `Class_Linear_STA`（线性滑模 + 平滑 STA）；目标仍是 `Target_Yaw`，反馈仍是 6020 编码器相对角与滤波后转速。**限位回收、待机、`YAW_USE_LINEAR_STA=false` 的编译回退仍使用原来的 P-P**，回收的“只许向内 + 30deg/s + 3000raw/200raw”语义不变。

- STA 内部已含目标微分前馈，正常 STA 分支不再叠加 `Dual_Yaw_Target_Rate_Applied_Dps`，否则斜坡期间会重复计入。
- 首版参数：`lambda=18`、`k1=300`、`k2=0`、`phi=3.5dps`、`z_max=2000`、`c_max=12000`、`target_rate_limit=700dps`；输出限幅/斜率沿用 15000raw / 4000raw per 2ms。
- 新增 CLion 监视：`Robot.Gimbal.Debug_Yaw_STA_S/Q/Correction/Compensation/Requested/Output/Flags`。
- 串口 38 路流的 I8~I11 已改为当前小 YAW 目标/反馈/速度目标/速度反馈（STA/P-P 通用），不再读 `PID_Yaw_Out/In`；`motor_yaw_6020` 第6/7路同理。
- 参数依据、状态机复位点、调参顺序与台架验收见 [`YAW_LINEAR_STA.md`](YAW_LINEAR_STA.md)。
- **注意**：代码里小 YAW 机械中位常量是 `-114.514deg`，而本文 9.1 节仍保留旧值 `-171.21deg` 与旧 ±37/±39 描述；上台架前先实测机械中位处 `Small_Yaw_Rel_Deg` 是否为 0，确认坐标后再调 STA。

## 9.2 PITCH

PITCH 是当前本工程的核心受控对象。

默认控制链路是：

```text
目标角度
 -> 角度环 PID
 -> 目标速度
 -> 速度阻尼环 PID
 -> 电流指令
 -> 低通滤波
 -> CAN2 0x3FE 第 1 路
```

当前稳定性措施包括：

- 输入死区
- 目标渐变
- 待机时目标同步到当前角度
- 待机退出时重新使能 4310
- 低通滤波与速度估计
- 可切换编码器 / DM_IMU / 板载 IMU 反馈源

但要注意：

> 当前默认宏是 **PITCH = BOARD_IMU 模式**；板载 BMI088 的 PITCH 角与角速度进入 PITCH 闭环。

## 9.3 板载 IMU 的当前角色

当前板载 BMI088 的定位是：

- 常开做姿态与零漂观察；
- 便于长期稳定性测试；
- 当前接管 PITCH 闭环，不接管小 YAW 编码器闭环；
- 更新放在主循环，避免卡住 1ms 实时节拍。

---

## 10. 发射机构控制说明

`Booster_Control()` 负责把整机状态写进发射模块：

- `Fire_Insurance`
- `Shoot_Flag`
- `Feeder_Locked`
- `Feeder_Wheel_Input`

`Booster.TIM_Calculate_PeriodElapsedCallback()` 负责完成：

- 摩擦轮目标速度
- 停轮刹车与收尾
- 拨弹盘目标电流/速度
- PID 计算
- 写入 CAN1 发送缓存

当前工程中，拨弹盘的输入主要来源于：

- VT13 的 `Wheel`
- 或 DR16 的 `Wheel`

待机时会强制：

- 保险关断
- Shoot 关闭
- Feeder 锁定
- Wheel 输入清零

---

## 11. 板间通信（当前版本重点）

板间通信由 `User_Files/4_Interaction/ita_board_link.*` 统一管理。

## 11.1 CAN 口

- 使用 **CAN2**

## 11.2 上板 -> 下板

当前已接通的帧：

- `0x310`：每 `10 ms` 发送控制帧；2026-09-13将byte3改为 `chassis_mode`（0手动/1逆时针自转/2导航），byte1/2仍为左摇杆X/Y，byte0为整机仲裁状态。右摇杆、滚轮均不进入底盘旋转命令。旧姿态字段仍保留，但不作为正式大YAW世界反馈。
- `0x312`：每 `5 ms` 发送外置大 YAW 平台 DM IMU 反馈。本次上板启动收到的第一帧有效 YAW 被定义为世界 `0°`；状态字节同时携带零点有效位和坐标 epoch。该零点只存在 RAM 中，不写 IMU 或电机 Flash。
- `0x313`：每 `5 ms` 发送统一 `BigYawCommand`。阻断时为 `DISABLED`；基础链路就绪但尚未确认时发送“当前反馈、零前馈”的 `HOLD`；只有下板通过 `0x315` 确认 `armed/output/ACK` 后才发送正式 `HOLD/FOLLOW` 目标。
- `0x314` 每 10 ms 发送大 YAW 参考系下的平移速度、状态和序号。底盘自转字段固定为零。USB 的 `vz` 表示大 YAW 角速度，详见 [USB 通信与导航](NUC_NAVIGATION_INTERFACE.md)。

> [大YAW低速闭环 2026-08-02] 正式下板已开放输出总开关，但总开关本身不是运行授权。待机、IMU/命令/电机反馈超时、epoch变化、目标越界或故障锁存都会使状态机发送 `Exit`；首次实机速度限制为 `0.15 rad/s`。

## 11.3 下板 -> 上板

当前正式下板发送：

- `0x311`：每 `10 ms` 回传 `6` 字节裁判基础数据：比赛阶段、剩余时间、当前血量和中部增益；上板已按相同结构解析。
- `0x315`：每 `5 ms` 回传 `BigYawState`：下板实际采用的大 YAW 连续角、角速度、在线/待机/armed/输出允许/故障状态；`seq` 是最近接受的 `0x313` 命令序号 ACK，不再是状态帧自增号。
- `0x316`：弹速回传。它已从旧 `0x312` 迁出，避免和上板大 YAW IMU 反馈复用同一 StdId。

## 11.4 当前协议的一个注意事项

板间总线上不再允许两个发送者用同一个 StdId 表示不同数据。即使控制器通常不接收自身发送帧，两个节点若同时发送相同 ID、不同数据，仍可能在数据段产生位错误。因此 `0x312` 现在只有“大 YAW IMU反馈”一种发送方向和语义。

---

## 12. 调试输出

当前调试出口由 `task_config.h` 控制。

## 12.1 USART1 默认模式

默认：

- `USER_TASK_UART1_MODE = USER_TASK_UART1_MODE_DEBUG`

因此 `USART1` 当前默认用于：

- `VOFA FireWater`
- `Serial_Debug`

## 12.2 VOFA

VOFA 输出使用 `mod_Vofa`，格式为带标签的 FireWater CSV 行，例如：

- `pitch_ctrl`
- `bmi088_ctrl`
- `bmi088_yaw`
- `bmi088_bias`
- `state`
- `board_tx_analog`
- `board_link_diag`

## 12.3 当前默认打开的重点调试组

默认打开的与当前问题最相关的组主要是：

- 板载 IMU 控制量
- 板载 IMU YAW 漂移分析
- 板载 IMU 零偏/温度

大多数其他组默认关闭，避免调试带宽过重影响控制节拍。

---

## 13. 输出总开关与单电机保护

所有输出最终都会被 `User_Task_Apply_Motor_Switches()` 兜底。

这个函数会在：

- `Task_Init()` 末尾执行一次；
- 1ms 周期里每次再执行一次；
- 主循环 `Task_Loop()` 里再执行一次。

这样做的作用是：

- 就算前台逻辑暂时异常，也能在发 CAN 之前再次把被禁用的通道强制清零；
- 关闭某一路电机时，不只是“不再更新目标”，而是直接把对应 CAN 槽位清成 0。

例如：

- 关闭 `YAW 6020` 时，会按 `USER_TASK_SMALL_YAW_CAN_BUS` 清当前总线的 `0x1FF [0:1]`（当前为 CAN1）；
- 关闭 `PITCH 4310` 时，会清 `CAN2 0x3FE 第 1 路`；
- 关闭发射各路时，会清对应 `CAN1 0x1FF` 槽位。

---

## 14. 构建与使用方法

## 14.1 CLion 方式

本工程已经提供 `CMakePresets.json`：

- `Debug`
- `Release`

在 CLion 中直接选择：

- **Configure Preset**: `Debug`
- **Build Preset**: `Debug`

即可构建 `C_Board.elf`。

## 14.2 命令行方式

配置：

```bash
cmake -DCMAKE_BUILD_TYPE=Debug --preset Debug -S . -B build/Debug
```

构建：

```bash
cmake --build --target C_Board --preset Debug
```

## 14.3 工具链

当前工程使用：

- `gcc-arm-none-eabi`
- `Ninja`
- `CMake >= 3.22`

对应工具链文件：

- `cmake/gcc-arm-none-eabi.cmake`

---

## 15. 常用改法速查

## 15.1 想把 USART1 改成上位机而不是调试

改 `task_config.h`：

```cpp
#define USER_TASK_UART1_MODE  USER_TASK_UART1_MODE_PC
```

注意：

- `PC` 和 `DEBUG` 不能同时开；
- 同时开会在编译期直接报错。

## 15.2 想切到 DR16 控制

改 `task_config.h`：

```cpp
#define USER_TASK_ENABLE_VT13_REMOTE  0
#define USER_TASK_ENABLE_DR16_REMOTE  1
```

## 15.3 想让 YAW 在本板闭环

至少需要改：

```cpp
#define USER_TASK_ENABLE_MOTOR_YAW_6020            1
#define USER_TASK_ENABLE_GIMBAL_YAW_LOCAL_CONTROL  1
#define USER_TASK_GIMBAL_YAW_CTRL_MODE             USER_TASK_GIMBAL_YAW_CTRL_MODE_LOCAL_ENCODER
```

如果要让 YAW 用 IMU 反馈，还要同步修改对应的 IMU 模式与总开关。

## 15.4 想让 PITCH 使用板载 IMU 反馈

改：

```cpp
#define USER_TASK_GIMBAL_PITCH_CTRL_MODE  USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU
```

并保持：

```cpp
#define USER_TASK_ENABLE_BOARD_IMU 1
```

否则会触发编译期错误。

## 15.5 想开板间通信调试波形

打开：

```cpp
#define USER_TASK_DEBUG_GROUP_BOARD_LINK_TX    1
#define USER_TASK_DEBUG_GROUP_BOARD_LINK_RX    1
#define USER_TASK_DEBUG_GROUP_BOARD_LINK_DIAG  1
```

---

## 16. 当前版本相对旧版 README 的关键变化

这份 README 相比旧版说明，已经按当前代码实际状态修正了以下内容：

1. **有限位小 YAW 默认由上板本地编码器闭环控制；下板 360° 大 YAW 仍独立控制**。
2. **DR16 默认开启、VT13 默认关闭**。
3. **PITCH 当前发送帧是 `CAN2 0x3FE`，反馈按 `0x301` 解析**，不再写成旧的 `0x200 / 0x201` 版本。
4. **板间通信已统一为 `ita_board_link.*` 管理**。
5. **`0x312` 已专用于上板向下板发送外置大 YAW IMU反馈；`0x313/0x315` 已接通安全验链；下板弹速兼容回传迁到 `0x316`**。
6. **板载 IMU 当前用于 PITCH 闭环；外置 DM_IMU 独立作为大 YAW 平台反馈**。

---

## 17. 使用建议

如果你接下来继续在这套工程上迭代，建议按下面顺序进行：

1. 先确认 `task_config.h` 的宏是否和你这次测试目标一致；
2. 再确认 `USART1 / USART3 / USART6` 的用途有没有冲突；
3. 然后确认 `YAW / PITCH / 发射 / 板间通信` 中，哪些由本板负责、哪些由下板负责；
4. 最后再打开对应的 VOFA 调试组，不要一次全开。

当前这版工程最适合作为：

> **上板小 YAW/PITCH/发射控制 + DR16 输入中枢 + CAN2 板间通信 + 双 IMU 反馈平台**

来继续往下改。
