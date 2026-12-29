# 巡航与自瞄接口（2026-11-21，2026-11-26 更新扫描摆动）

本说明对应 AAA_SENTRY_HIGH 与配套 AAA_SENTRY_LOW。CAN2 0x313 的巡航 mode=3 需要配套下板支持。USB 默认仍为单独 SP 自瞄，整合模式和单独导航使用 [V2 链路](NUC_NAVIGATION_INTERFACE.md)。

## 模式与参数

| 参数/入口 | 当前设置 | 作用 |
|---|---|---|
| HIGH `User_Files/5_Task/task_config.h`：`USER_TASK_S1_UP_CRUISE` | 1 | 左拨杆上档：0=小陀螺，1=巡航；编译后生效 |
| `USER_TASK_CRUISE_ALIGN_RATE_DPS` | 200°/s | 大 YAW 世界目标向当前枪口朝向推进；小 YAW 维持原枪口方向，避免主动快速回中 |
| `USER_TASK_CRUISE_ALIGN_ERROR_DEG` | 7° | 小 YAW 实际相对中心误差绝对值严格小于 7°，即可开始扫描；不增加确认时间 |
| `USER_TASK_CRUISE_PITCH_RATE_DPS` | 73°/s | 巡航 Pitch 目标变化速度 |
| `USER_TASK_CRUISE_PITCH_TOP_DEG` / `USER_TASK_CRUISE_PITCH_BOTTOM_DEG` | 0° / −21° | 扫描只在 0°～−21° 之间往返；进入扫描时若目标在区间外，先按同一速率收回，不产生目标阶跃 |
| `USER_TASK_CRUISE_SMALL_YAW_SWEEP_DEG` | 37° | 小 YAW 相对大 YAW 中位的摆动幅值，范围 ±37° |
| `USER_TASK_CRUISE_SMALL_YAW_WORLD_RATE_DPS` | 86°/s | 枪口**世界系**摆动速率；相对速率按“方向×86−大YAW实测速率”反算，两段世界速度都≈86°/s |
| LOW `crt_chassis.h`：`USER_CHASSIS_SPIN_CCW_WZ_RAD_S` | 3.7 rad/s | 小陀螺/巡航共用；只修改自转，平移与导航不变 |
| 巡航大 YAW 相对速度 | −0.77×底盘执行指令 | 在 LOW 同周期运动学之后，直接使用轮速限幅/缩放后的 `Chassis_Body_Output_Wz_Rad_S` |

巡航依次执行“大 YAW 对齐 → 大小 YAW 一起扫描”。扫描时 Pitch 目标在 0°～−21° 之间按 73°/s 往返；小 YAW 在相对中位 ±37° 之间往返，但**相对速率按世界等速反算**：`rel = 方向×86 − 大YAW实测世界速率`，因此大 YAW 世界慢转（约 49°/s）时顺/逆两段的相对速度不同（约 37°/135°/s），枪口世界摆动速度却都约 86°/s，不会出现“跟着大 YAW 一段慢、逆着一段快”的现象。首段从对齐完成时的实测小 YAW 角起步，并取顺着大 YAW 世界转向的慢段，避免目标阶跃和 135°/s 起步。大 YAW 目标始终等于实测反馈，运动仍由下板 mode=3 按底盘执行指令生成，因此摆动只叠加在小 YAW 关节上，不改变大 YAW 原有运动；平均世界转速仍为大 YAW 的世界转速，全向覆盖周期不变。发现有效视觉目标后同一 2ms 控制周期恢复正常双 YAW 分配，枪口目标从实际枪口角接续；大 YAW 的轨迹从实际世界角和实际世界速度接续，不重复启动小 YAW 接管握手。巡航开启且目标失效时，立即重新对齐并扫描，沿用原有 80ms USB 超时，不新增丢失确认延迟。

扫描期间小 YAW 的速度前馈不再强制为 0：`Small_Yaw_Relative_Feedforward_Dps = gain × (枪口世界目标速率 − 大 YAW 实测速率)`，扫描时等于当时段的相对速率（约 ±37/±135°/s），用于让关节真正跟住世界等速摆动；仅靠位置环追匀速目标会出现明显滞后、实际摆幅缩水。若配置的世界摆速小于“|大 YAW 实测世界转速|+5”，会自动抬高并置位 `Cruise_Small_Yaw_World_Rate_Limited`，保证慢段相对速度不会反向。

巡航速度使用既有底盘指令到大 YAW 世界系的符号适配 `chassis_world = -body_wz`，然后计算 `relative = -0.77 * chassis_world`（当前 LOW `big_yaw_velocity.h`），最终再乘既有电机输出方向。不要在电机原始速度、车轮指令坐标和世界坐标之间直接比较正负号。相对速度与底盘执行指令严格按此比例生成；实际机械跟踪及方向仍需实机验证。

## 算法接管和开火

| USB 下行 | 云台 | 算法请求 |
|---|---|---|
| SP 0 或 V2 0 | 释放目标，UP 默认恢复巡航 | 撤销 |
| SP 1 | 自瞄跟随 | 请求，仍受 S2 限制 |
| V2 1 | 自瞄跟随 | 撤销 |
| V2 2 | 自瞄跟随 | 请求，仍受 S2 限制 |
| 超时或姿态无效 | 释放目标 | 撤销 |

单独自瞄保留旧 SP 的 43 字节姿态上报，上行 mode=1 表示识别接口常开。整合模式尚未定义 V2 上行，当前不发送 SP 帧。

## DR16 拨杆

| 拨杆 | 档位 | 修改后的行为 |
|---|---|---|
| 左 S1 | 上 | 小陀螺，无目标时默认巡航，有目标时自瞄优先 |
| 左 S1 | 中 | 原手动底盘控制，允许自瞄，无巡航 |
| 左 S1 | 下 | 请求导航，单独 SP 自瞄或导航超时进入 NAV_WAIT。无目标时手动云台，有目标时自瞄优先 |
| 右 S2 | 上 | 摩擦轮关闭，拨弹锁定，自瞄仍可接管 |
| 右 S2 | 中 | 仅允许滚轮控制拨弹 |
| 右 S2 | 下 | 锁定滚轮，仅允许有效的算法请求 |

## 修改位置与验证

| 文件 | 修改 |
|---|---|
| HIGH `task_config.h` | 巡航宏与对齐、摆动参数 |
| HIGH `ita_robot.cpp/.h` | 自瞄常开、巡航请求与 Pitch 联动、算法开火路由、上行 mode |
| HIGH `rbt_dual_yaw_allocator.cpp/.h` | 对齐/扫描目标来源与正常分配切换；扫描时小 YAW 世界等速摆动状态 |
| HIGH `rbt_gimbal.cpp/.h`、`rbt_cruise_motion.h` | Pitch 0°～−21° 扫描（含区间外平滑收回）、世界等速摆动器，自瞄优先 |
| HIGH `ita_robot.cpp`、`mod_nuc_communication.cpp` | 分别处理 SP 和 V2 请求，经过 S2 仲裁 |
| HIGH `ita_board_link.cpp/.h`、LOW `ita_robot.cpp` | CAN2 0x313 mode=3 配套收发及相对速度执行 |
| LOW `big_yaw_velocity.h`、`crt_chassis.h` | 相对速度系数与底盘自转设置（当前 0.77、3.7 rad/s） |
| HIGH `tests/cruise/` | 主机回归：对齐阈值、双向扫描接管、丢目标、Pitch 限位/区间外进入、小 YAW ±37° 世界等速摆动与前馈、协议、遥控档位和开火归属 |

主机测试使用真实分配器、CRC解析和速度计算；遥控/拨弹路由从源码提取，并用硬件替身执行。它们验证软件目标及状态，不证明实机速度、定位误差或机械跟踪性能。

```powershell
python tests/cruise/run_tests.py --high-root . --low-root ../../AAA_SENTRY_LOW --build build/cruise-host --cxx <可用的主机g++.exe>
```

实机观察 `Dual_Yaw.Cruise_State`（0正常/1对齐/2扫描）、`Dual_Yaw.Cruise_Small_Yaw_Sweep_Deg`、`Dual_Yaw.Cruise_Small_Yaw_Sweep_Rate_Dps`、`Dual_Yaw.Cruise_Small_Yaw_World_Rate_Limited`、`Small_Yaw_Target_Deg`、`Small_Yaw_Feedback_Deg`、`Small_Yaw_Relative_Feedforward_Dps`、`Command_Tx_Mode`、`Cached_AutoAim_Valid`、`Booster.Algorithm_Fire_Request`、LOW `Chassis_Body_Output_Wz_Rad_S` 和大 YAW 电机指令。200°/s、73°/s（Pitch）与 86°/s（小 YAW 世界摆动）都是目标轨迹速度；相对速度应呈约 37/135°/s 两段、时长约 2s/0.55s，平均世界转速应与改前一致。实际速度、端点跟踪、换向过冲以及突变时的机械/电流响应需要测量。未调整 PID、机械零点或电机方向。
