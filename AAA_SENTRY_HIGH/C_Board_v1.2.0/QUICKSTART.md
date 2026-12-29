# C_Board v1.2.0 快速上手指南

> **面向对象：** 熟悉这套底层框架、有嵌入式开发经验的接手者  
> **阅读时间：** 30 分钟  
> **目标：** 快速理解应用层架构，完成首次上电调试

---

## 一、这套代码做什么

这是 RoboMaster 机器人的**上板控制器**，运行在 STM32F407 上，负责：

### 核心功能
- **云台控制**：上板有限位 YAW（6020）+ PITCH（达妙 4310）
- **发射机构**：左右摩擦轮（3508）+ 拨弹盘（2006）
- **板间通信**：通过 CAN2 与下板交互（遥控指令下发 + 裁判数据回传）
- **上位机通信**通过原生 USB CDC，默认使用旧 SP 单独自瞄，详见 [USB 通信与导航](NUC_NAVIGATION_INTERFACE.md)。

### 控制架构
```
遥控器输入（DR16/VT13）
    ↓
状态仲裁（待机/遥控/键鼠）
    ↓
云台控制 + 发射机构控制
    ↓
CAN 发送（电机指令）+ 板间通信
```

---

## 二、代码结构（应用层）

```
User_Files/
├── 1_Middlleware/          # 底层框架（你已熟悉）
│   ├── 1_Driver/           # CAN、UART、TIM 驱动
│   └── 2_Algorithm/        # PID、滤波器、FSM
│
├── 2_Module/               # 功能模块
│   ├── Motor/              # 电机驱动（DJI、达妙）
│   ├── IMU/                # 姿态传感器（DM_IMU、BMI088）
│   ├── Remote/             # 遥控器（DR16、VT13）
│   ├── PC_Communicate/     # 上位机协议
│   └── Referee/            # 裁判系统
│
├── 3_Robot/                # 机器人子系统（重点）
│   ├── Gimbal/             # 云台控制
│   │   ├── rbt_gimbal.h/cpp
│   │   └── Gimbal_Motor/
│   └── Booster/            # 发射机构
│       ├── rbt_booster.h/cpp
│       └── Booster_Motor/
│
├── 4_Interaction/          # 交互层（重点）
│   ├── ita_robot.h/cpp               # 总控 + 状态机
│   └── ita_board_link.h/cpp          # 板间通信
│
└── 5_Task/                 # 任务层（配置入口）
    ├── task_config.h                 # 核心配置文件 ⭐
    ├── task_config.cpp               # 初始化 + 主循环
    └── task_callback.h/cpp           # 定时器回调
```

---

## 三、核心配置文件：`task_config.h`

这是**唯一需要频繁修改的配置文件**，所有功能开关都在这里。

### 3.1 电机输出开关

```c
// 总开关：调试时可以一键关闭所有电机
#define USER_TASK_ENABLE_MOTOR_OUTPUT                 1

// 单电机开关：单独调试时只开启对应电机
#define USER_TASK_ENABLE_MOTOR_YAW_6020               1   // 上板 YAW
#define USER_TASK_ENABLE_MOTOR_PITCH_4310             1   // PITCH
#define USER_TASK_ENABLE_MOTOR_FRICTION_RIGHT_3508    1   // 右摩擦轮
#define USER_TASK_ENABLE_MOTOR_FRICTION_LEFT_3508     1   // 左摩擦轮
#define USER_TASK_ENABLE_MOTOR_FEEDER_2006            1   // 拨弹盘
```

### 3.2 云台控制模式（核心）

```c
// PITCH 控制模式
#define USER_TASK_GIMBAL_CTRL_MODE_ENCODER            0   // 编码器反馈
#define USER_TASK_GIMBAL_CTRL_MODE_DM_IMU             1   // 达妙 IMU
#define USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU          2   // 板载 BMI088

#define USER_TASK_GIMBAL_PITCH_CTRL_MODE              USER_TASK_GIMBAL_CTRL_MODE_BOARD_IMU

// YAW 控制模式
#define USER_TASK_GIMBAL_YAW_CTRL_MODE_LOCAL_ENCODER  1   // 本板编码器闭环
#define USER_TASK_GIMBAL_YAW_CTRL_MODE                USER_TASK_GIMBAL_YAW_CTRL_MODE_LOCAL_ENCODER
```

**当前配置：**
- PITCH：板载 BMI088 反馈（陀螺仪 + 加速度计融合）
- YAW：6020 编码器反馈（上板有限位 YAW）

### 3.3 PITCH 角度限位

```c
#define USER_TASK_GIMBAL_PITCH_TARGET_MIN_DEG         (-10.0f)   // 最小角度
#define USER_TASK_GIMBAL_PITCH_TARGET_ZERO_DEG        (0.0f)     // 控制零点
#define USER_TASK_GIMBAL_PITCH_TARGET_MAX_DEG         (37.0f)    // 最大角度
#define USER_TASK_GIMBAL_PITCH_ENCODER_ZERO_DEG       (231.55f)  // 编码器零点标定值
```

### 3.4 串口用途切换

```c
#define USER_TASK_UART1_MODE_PC                       0   // 上位机/自瞄
#define USER_TASK_UART1_MODE_DEBUG                    1   // VOFA 调试

#define USER_TASK_UART1_MODE                          USER_TASK_UART1_MODE_DEBUG
```

USB 链路通过 `USER_TASK_USB_MODE` 选择。单独自瞄使用 `USER_TASK_USB_MODE_AIM_SP`，单导航使用 `USER_TASK_USB_MODE_NAV_V2`，整合使用 `USER_TASK_USB_MODE_FUSION_V2`。在单独自瞄模式下，S1 DOWN 使底盘进入导航等待，手动底盘请用 MIDDLE。

### 3.5 调试输出分组

```c
#define USER_TASK_DEBUG_GROUP_PITCH_CTRL               0   // PITCH 控制链
#define USER_TASK_DEBUG_GROUP_BOARD_IMU_CTRL           0   // 板载 IMU
#define USER_TASK_DEBUG_GROUP_FRICTION_RIGHT_3508      0   // 右摩擦轮
#define USER_TASK_DEBUG_GROUP_BOARD_LINK_TX            1   // 板间下发
```

**调试技巧：** 只打开当前问题相关的组，避免打印过重。

---

## 四、控制流程（数据流）

### 4.1 主循环调度

```
TIM3 @ 1kHz 定时器中断
├── 1ms: 目标计算
│   └── Robot.TIM_1ms_Calculate_Callback()
│
├── 2ms: 控制计算 + CAN 发送
│   └── Robot.TIM_2ms_Control_Callback()
│       ├── 云台 PID 计算
│       ├── 发射机构控制
│       └── CAN 发送电机指令
│
├── 5ms: 自瞄 YAW 下发
│   └── Robot.TIM_5ms_AutoAim_Yaw_Send_Callback()
│
└── 10ms: 状态仲裁 + 板间通信
    └── Robot.TIM_10ms_Control_Callback()
        ├── 状态仲裁（待机/遥控/键鼠）
        ├── 板间通信（0x310）
        └── 上位机通信
```

### 4.2 云台控制链（PITCH）

```
遥控器输入 / 自瞄目标
    ↓
Update_Target_Pitch_From_Input()
    ↓
Control_Pitch_Normal()
    ├── 角度环：angle_error → target_omega (dps)
    ├── 速度环：(target_omega + FF) - measured_omega → target_current
    └── 重力前馈：feedback_angle → gravity_current
    ↓
CAN2 发送（达妙 4310）
```

### 4.3 发射机构控制链

```
遥控器 wheel / 鼠标左键
    ↓
TIM_Calculate_PeriodElapsedCallback()
    ├── 摩擦轮状态机
    │   ├── 启动阶段：斜坡 + 补偿
    │   ├── 稳态阶段：速度 PI + 前馈
    │   └── 停机阶段：硬刹车 → 比例刹车
    │
    └── 拨弹盘速度环（与摩擦轮联锁）
    ↓
CAN1 发送（3508 + 2006）
```

---

## 五、快速上手步骤

### 5.1 硬件连接确认

- [ ] **CAN1**：左摩擦轮（ID6）、拨弹盘（ID1）、右摩擦轮（ID8）
- [ ] **CAN2**：YAW 6020（ID1）、PITCH 4310（ID1）、板间通信
- [ ] **USB CDC** 连接 NUC，USART1 保留 VOFA 调试
- [ ] **USART3**：DR16 遥控器（波特率 100000）
- [ ] **SPI1**：板载 BMI088 IMU

### 5.2 首次上电流程

1. **检查配置**
   - 打开 `task_config.h`
   - 确认电机 ID 与实际硬件一致
   - 确认 `USER_TASK_UART1_MODE` 设置正确

2. **单电机测试**
   - 只开启一个电机使能开关
   - 验证电机方向和反馈是否正常
   - 逐个测试所有电机

3. **IMU 校准**
   - 上电后保持静止 2 秒
   - 等待陀螺仪零偏自动校准完成
   - 观察串口输出确认校准成功

4. **遥控器测试**
   - 确认 DR16 左拨杆上位（待机模式）
   - 拨到中位，进入遥控模式
   - 测试摇杆控制是否正常

### 5.3 常见问题排查

| 现象 | 可能原因 | 检查位置 |
|------|---------|---------|
| PITCH 不动 | 电机未使能 / IMU 未就绪 | `USER_TASK_ENABLE_MOTOR_PITCH_4310` |
| 摩擦轮方向反 | 电流符号错误 | `rbt_booster.h` → `Friction_*_Current_Sign` |
| 拨弹盘不转 | 摩擦轮联锁 / wheel 阈值 | `Friction_Enable_To_Feeder_Delay_ms` |
| 板间通信断开 | CAN2 线序 / 终端电阻 | 示波器查看 CAN2_H/L 波形 |
| 自瞄不生效 | USB 模式或协议不匹配 | 检查 `USER_TASK_USB_MODE`、有效帧与板载 IMU 状态 |
| IMU 数据异常 | 未完成校准 / SPI 连接 | 上电保持静止 2 秒 |

---

## 六、关键调参位置

### 6.1 PITCH 串级 PID

**文件：** `User_Files/3_Robot/Gimbal/rbt_gimbal.h`

```cpp
namespace Gimbal_Tune
{
    // 外环：角度误差 → 目标角速度
    constexpr float PITCH_ANGLE_KP = 18.0f;
    constexpr float PITCH_ANGLE_KI = 6.0f;
    constexpr float PITCH_ANGLE_KD = 0.3f;
    
    // 内环：速度误差 → 电流
    constexpr float PITCH_SPEED_KP = 36.0f;
    constexpr float PITCH_SPEED_KI = 0.0f;
    
    // 重力补偿
    constexpr float PITCH_GRAVITY_BASE_RAW = 580.0f;
    constexpr float PITCH_GRAVITY_SIN_RAW = 120.0f;
    constexpr float PITCH_GRAVITY_COS_RAW = 320.0f;
}
```

**调参建议：**
- 静止时下坠 → 增大 `PITCH_GRAVITY_BASE_RAW` 或 `PITCH_GRAVITY_COS_RAW`
- 响应慢 → 增大 `PITCH_ANGLE_KP`
- 稳态有静差 → 增大 `PITCH_ANGLE_KI`
- 振荡 → 减小 `PITCH_SPEED_KP`

### 6.2 摩擦轮控制参数

**文件：** `User_Files/3_Robot/Booster/rbt_booster.h`

```cpp
class Class_Booster
{
public:
    // 速度 PI
    float Friction_Right_PID_Kp = 0.046f;
    float Friction_Right_PID_Ki = 0.024f;
    
    // 启动阶段
    float Friction_Right_Spinup_Extra_Current = 1.80f;  // 启动补偿
    float Friction_Spinup_Error_Threshold_RPM = 150.0f; // 大电流退出门限
    
    // 稳态阶段
    float Friction_Right_Feedforward_Gain = 0.0019f;    // 前馈增益
    float Friction_Right_Run_Trim_Current = 0.02f;      // 稳态 trim
    
    // 停机阶段
    float Friction_Stop_Kick_Current = 20.0f;           // 硬刹车电流
    float Friction_Stop_Soft_Brake_Kp = 0.055f;         // 比例刹车
};
```

**调参建议：**
- 启动慢 → 增大 `Friction_*_Spinup_Extra_Current`
- 稳态有静差 → 调整 `Friction_*_Run_Trim_Current`
- 停机慢 → 增大 `Friction_Stop_Kick_Current`
- 左右不同步 → 调整 `Friction_*_Sync_Kp`

---

## 七、调试工具

### 7.1 VOFA 实时波形

1. 切换 `USER_TASK_UART1_MODE` 到 `DEBUG`
2. 打开对应调试组开关（如 `USER_TASK_DEBUG_GROUP_PITCH_CTRL`）
3. VOFA 连接串口，协议选择 `FireWater`
4. 查看实时波形：目标/反馈/误差/输出

### 7.2 串口文本打印

```c
#define USER_TASK_ENABLE_SERIAL_TEXT_DEBUG            1
```

输出格式：`pitch_imu_check:target,feedback,error,current,...`

### 7.3 CAN 总线监控

使用 USBCAN 或示波器监控关键帧：
- **CAN1**: 0x200（拨弹盘）、0x1FF（摩擦轮）
- **CAN2**: 0x1FF（YAW）、0x200（PITCH）、0x310（板间控制）

---

## 八、板间通信协议（CAN2）

### 8.1 上板 → 下板（0x310，2ms 周期）

| Byte | 字段 | 说明 |
|------|------|------|
| 0 | robot_status | 0=待机，1=遥控，2=键鼠 |
| 1 | left_x | 左摇杆横向（-100~100） |
| 2 | left_y | 左摇杆纵向（-100~100） |
| 3 | right_x | 右摇杆横向（-100~100） |
| 4~5 | imu_yaw_cdeg | 云台 YAW 角度（0.01°） |
| 6~7 | imu_yaw_total_ddeg | 云台累计 YAW（0.1°） |

### 8.2 下板 → 上板（0x311）

| Byte | 字段 | 说明 |
|------|------|------|
| 0~1 | HeatMax | 枪口热量上限 |
| 2~3 | HeatCD | 冷却速率 |
| 4~5 | HeatNow | 当前热量 |
| 6~7 | ChassisPowerMax | 底盘功率上限 |

---

## 九、常见修改场景

### 场景 1：更换 PITCH 电机

1. 修改 `task_config.h` 中 `USER_TASK_CAN2_PITCH_FB_ID`
2. 重新标定零点：`USER_TASK_GIMBAL_PITCH_ENCODER_ZERO_DEG`
3. 调整 PID 参数（`rbt_gimbal.h` → `Gimbal_Tune`）

### 场景 2：调整 PITCH 限位

修改 `task_config.h` 中：
- `USER_TASK_GIMBAL_PITCH_TARGET_MIN_DEG`
- `USER_TASK_GIMBAL_PITCH_TARGET_MAX_DEG`

同步修改 `rbt_gimbal.h` 中：
- `Gimbal_Tune::PITCH_TARGET_MIN_DEG`
- `Gimbal_Tune::PITCH_TARGET_MAX_DEG`

### 场景 3：更换摩擦轮电机 ID

修改 `task_config.h` 中：
- `USER_TASK_CAN1_FRICTION_LEFT_FB_ID`
- `USER_TASK_CAN1_FRICTION_RIGHT_FB_ID`
- `USER_TASK_CAN1_0X1FF_FRICTION_LEFT_SLOT`
- `USER_TASK_CAN1_0X1FF_FRICTION_RIGHT_SLOT`

验证电流符号：`rbt_booster.h` → `Friction_*_Current_Sign`

### 场景 4：切换遥控器（DR16 ↔ VT13）

```c
#define USER_TASK_ENABLE_VT13_REMOTE                  1
#define USER_TASK_ENABLE_DR16_REMOTE                  0
```

---

## 十、注意事项

1. **控制周期严格性**  
   2ms 控制周期不可被阻塞，避免在中断中执行耗时操作

2. **IMU 校准**  
   上电后保持静止 2 秒，等待陀螺仪零偏自动校准完成

3. **电机方向**  
   首次上电务必单独测试每个电机的转向，避免机械损坏

4. **CAN 终端电阻**  
   CAN1/CAN2 总线两端必须接 120Ω 终端电阻

5. **板间通信**  
   下板必须正确解析 0x310 帧，否则底盘无法响应

---

## 十一、文件索引

### 核心配置
- `User_Files/5_Task/task_config.h` - 所有功能开关和配置

### 云台控制
- `User_Files/3_Robot/Gimbal/rbt_gimbal.h` - PITCH PID 参数
- `User_Files/3_Robot/Gimbal/rbt_gimbal.cpp` - 云台控制逻辑

### 发射机构
- `User_Files/3_Robot/Booster/rbt_booster.h` - 摩擦轮参数
- `User_Files/3_Robot/Booster/rbt_booster.cpp` - 发射控制逻辑

### 板间通信
- `User_Files/4_Interaction/ita_board_link.h` - 通信协议定义
- `User_Files/4_Interaction/ita_board_link.cpp` - 通信实现

### 总控
- `User_Files/4_Interaction/ita_robot.h` - 状态机定义
- `User_Files/4_Interaction/ita_robot.cpp` - 状态仲裁逻辑

---

**祝调试顺利！如有问题，优先检查 `task_config.h` 中的配置开关。**
