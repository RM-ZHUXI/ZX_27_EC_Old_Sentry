# 小 YAW 线性滑模 + STA（2026-11-26）

适用工程：`AAA_SENTRY_HIGH/C_Board_v1.2.0`。本文记录小 YAW 正常闭环从原“纯 P-P 串级”切换为 `Class_Linear_STA`（线性滑模 + 平滑 STA）的实现范围、参数依据、状态机复位点、调试变量和台架验证方法。

> 结论先行：算法复用 PITCH 的 `User_Files/1_Middlleware/2_Algorithm/STA/alg_linear_sta.*`，没有新增控制库；云台侧改动集中在 4 个源文件（另加一处串口 PID 注释）。**限位回收、待机、`YAW_USE_LINEAR_STA=false` 的编译回退仍使用原 P-P**，回收的“只许向内 + 30deg/s 限速 + 3000raw 限流”语义不被改变。

---

## 1. 控制链路

正常闭环：

```text
Target_Yaw（双YAW分配器给出，±73deg，1.3deg/2ms 斜坡）
  -> STA: e = Target_Yaw - 编码器相对角
  -> 滑模面 s = lambda*e + goal_rate - omega_filtered
  -> 即时项 c = clamp(k1*sqrt(|s|)*q, ±12000)         q = clamp(s/3.5, ±1)
  -> 慢补偿 z += k2*q*dt（|z| ≤ 2000）
  -> 总请求 u = c + z（小YAW无重力前馈，feedforward 固定 0）
  -> 总限幅 ±15000 raw、斜率 4000 raw/2ms
  -> CAN1 0x1FF[0:1] -> 6020 内置电流环
```

限位回收/待机/回退：

```text
Target_Yaw -> PID_Yaw_Out(18 dps/deg, ±540dps) [+ 分配器速率前馈]
           -> PID_Yaw_In(87.27 raw/dps, 死区3.44dps, ±15000/3000raw)
           -> Move_Towards(4000/200 raw per 2ms) -> CAN1 0x1FF
```

`goal_rate` 是 `Target_Yaw` 的相邻周期差分，限幅 ±700deg/s。由于 `Target_Yaw` 本来就由 `YAW_TARGET_STEP_MAX=1.3deg/2ms` 斜坡推进，这个前馈已经等效于原分配器给的“枪口目标速率 - 大YAW实测速率”；正常 STA 分支**不再叠加** `Dual_Yaw_Target_Rate_Applied_Dps`，否则斜坡期间会重复计入。`Dual_Yaw_Target_Rate_Applied_Dps` 仍保留给 P-P 回退和诊断。

---

## 2. 参数

集中修改 `rbt_gimbal.h` 的 `Gimbal_Tune`：

| 参数 | 当前值 | 单位/作用 | 首版依据 |
|---|---:|---|---|
| `YAW_USE_LINEAR_STA` | `true` | 正常闭环算法开关 | `false` 回到原 P-P |
| `YAW_STA_LAMBDA` | 18 | 1/s，位置误差→速度 | 旧角度环 Kp=18dps/deg |
| `YAW_STA_K1` | 300 | raw/sqrt(dps)，即时修正 | 1deg 误差旧电流约1271raw：1271/sqrt(18)≈300 |
| `YAW_STA_K2` | 0 | raw/s，慢补偿 | 旧环无积分，首版先0；稳定后30~90 |
| `YAW_STA_BOUNDARY_DPS` | 3.5 | deg/s，边界层 | 旧速度环死区3.44dps |
| `YAW_STA_Z_MAX_RAW` | 2000 | raw，z 上限 | 预留摩擦/线缆偏置 |
| `YAW_STA_CORRECTION_MAX_RAW` | 12000 | raw，c 上限 | 留2000给z，总和<15000 |
| `YAW_STA_TARGET_RATE_LIMIT_DPS` | 700 | deg/s，只裁目标微分前馈 | 覆盖1.3deg/2ms=650dps |

STA 的输出限幅/斜率不另立参数，`Class_Gimbal::Init` 在组装 `LinearSTAConfig` 时直接取：

- `output_limit = YAW_CURRENT_LIMIT_RAW_DM = 15000`；
- `output_slew = YAW_CURRENT_SLEW_RAW_PER_CYCLE_DM / GIMBAL_DT = 4000/0.002 = 2e6 raw/s`。

这样正常 P-P、STA、回收三处不会出现两套限幅漂移；回收单独使用 `SMALL_YAW_RECOVERY_CURRENT_LIMIT_RAW=3000` 和 `..._SLEW=200raw/2ms`。

### 2.1 为什么 k1=300

旧 P-P 在 1deg 静态误差时的电流：

```text
omega* = 18*1 = 18dps
I* = (18 - 3.44) * 87.27 ≈ 1271raw
```

STA 在 1deg 时 `s = 18 + 0 - 0 = 18dps`，取 `k1 = 1271/sqrt(18) ≈ 300`，即可在这个最常用的小误差点对齐旧电流。

注意 STA 的边界层内不是线性 `k1/phi`，而是：

```text
|s| < phi: c = (k1/phi) * s * sqrt(|s|)
|s| >= phi: c = k1 * sqrt(|s|) * sign(s)
```

零点附近增益趋近 0，所以它比带死区的 P 更安静；中段按 sqrt 长。以 k1=300、phi=3.5 计算：

| s (dps) | 0.5 | 1 | 2 | 3.5 | 10 | 20 | 50 | 100 | 200 | 500 | 1000 | 1600 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| c (raw) | 30 | 86 | 242 | 561 | 949 | 1342 | 2121 | 3000 | 4243 | 6708 | 9487 | 12000(限) |

因此这套参数的特点是：**1deg 附近与旧环相当，0.3~1deg 更硬，5deg 以上明显比旧环软**（旧环 5deg 时约 7554raw，10deg 已 15000raw 饱和）。如果大误差/强扰动响应不够，优先把 k1 加到 450~600，而不是先加 c_max；c_max 只是硬限，sqrt 曲线很难摸到 12000。

---

## 3. 状态机与复位点

STA 只在**正常闭环**分支运行。以下位置已显式 `Yaw_Motor.Reset_Control()`（内部 `Linear_STA.Reset(false)`，清 z 并把斜率基准 `Last_Output_Raw` 清 0）：

| 位置 | 原因 |
|---|---|
| `Class_Gimbal::Init` 末尾之前（`Init_Control`） | 上电初始化 |
| `Set_Standby_Mode()` 两个边沿 | 待机进入/退出都不继承旧状态 |
| `TIM_Calculate` 的 `Standby_Mode` 分支 | 每周期保持零输出/零状态 |
| 首次反馈/反馈恢复的零电流同步分支 | 一个 2ms 零电流周期后冷启动 |
| 越界回收入口 | 防止 z 在限位附近继续积分 |
| 越界回收退出 | 交还正常闭环前冷启动 |
| `yaw_output_allowed=false` 的 else 分支 | 任何安全门禁止输出时同步清状态 |

回收分支本身不调用 STA；它继续使用两级 P-P、±30dps 向内限速和 3000raw/200raw 权限。因此 STA 参数不会影响“越过 ±73/±77 后自动回安全区”的既有行为。

`Class_Gimbal_Yaw_Motor::Output()` 每次真正写 CAN 缓存时记录 `Last_Output_Raw`，STA 用它作为下一拍斜率基准；这与 PITCH 的 `Last_Output_Raw` 语义一致，不能拿目标电流或旧 PID 输出代替。

---

## 4. 调试变量

CLion 直接监视（均为 `Class_Gimbal` 成员）：

```text
Robot.Gimbal.Debug_Yaw_STA_S
Robot.Gimbal.Debug_Yaw_STA_Q
Robot.Gimbal.Debug_Yaw_STA_Correction
Robot.Gimbal.Debug_Yaw_STA_Compensation
Robot.Gimbal.Debug_Yaw_STA_Requested
Robot.Gimbal.Debug_Yaw_STA_Output
Robot.Gimbal.Debug_Yaw_STA_Flags
Robot.Gimbal.Debug_Yaw_Target_Speed     // STA 周期 = speed_target
Robot.Gimbal.Debug_Yaw_Current_Command  // STA 周期 = 限幅/斜率后的输出
Robot.Gimbal.Last_Yaw_Output_Current
```

`Debug_Yaw_STA_Flags` 与 `LinearSTADebug` 位定义一致：

| 位值 | 含义 |
|---:|---|
| 1 | 本次 STA 计算有效 |
| 2 | 即时修正 c 限幅 |
| 4 | 最终请求超过总电流限幅 |
| 8 | 电流变化率受限 |
| 16 | 慢补偿 z 触限 |
| 32 | 同步所需 z 超界，锁存至复位 |
| 64 | 输入/计算无效，输出零 |
| 128 | 本周期冷启动，z 从 0 开始 |
| 256 | 目标微分速度触及 ±700dps 限幅 |

正常 STA 周期应满足：`S ≈ 18*(Target_Yaw - 反馈角) + goal_rate - 反馈速度`，`Requested ≈ Correction + Compensation`，`Output` 相邻周期变化不超过 4000raw（或受总限幅约束）。P-P/回收/待机时这些变量每周期先清零，不会显示上一拍残留。

### 4.1 串口/VOFA 通道（2026-11-26 修正）

之前串口的小YAW输出恒为0，是因为遥测读的是 `PID_Yaw_Out/In` 的 Target/Now；STA 模式下这两级 PID 不参与正常闭环，自然全是0。已改为读当前控制器信号，通道顺序和单位不变：

| 通道 | 当前内容 |
|---|---|
| 38路流 I8 | `Target_Yaw`，小YAW角度目标 deg |
| 38路流 I9 | `Debug_Yaw_Feedback_Deg`，小YAW角度反馈 deg |
| 38路流 I10 | `Debug_Yaw_Target_Speed`，当前控制器速度目标 deg/s（STA=滑模面速度目标；P-P=角度环输出+FF） |
| 38路流 I11 | `Debug_Yaw_Feedback_Dps`，当前控制器速度反馈 deg/s（默认6020滤波转速） |
| `motor_yaw_6020` 第6/7路 | 当前速度目标 / 当前电流指令（不再是 `PID.Get_Out()`） |

> 注：`gimbal_pid` 组当前只在代码里声明数组，没有对应的发送语句（预存问题），本次只把第4/5路在 STA 模式下改成 `lambda/k1`，没有补发送逻辑；台架请以 38 路流或 `motor_yaw_6020` 为准。

`Get_Debug_Yaw_Feedback_Dps()` 是本次新增的只读 getter，内部调用 `Get_Yaw_Feedback_Dps()`，默认编码器模式下与 `Yaw_Motor.Get_Filter_Omega()` 同源。38路遥测的 `multi_axis_telemetry_check.py` 已同步更新并通过。

38路流本身没有小YAW电流通道；要看电流指令请开 `USER_TASK_DEBUG_SHOW_YAW_6020`（`motor_yaw_6020` 第7路），或直接在 CLion 看 `Debug_Yaw_Current_Command` / `Debug_Yaw_STA_Output`。

---

## 5. 台架调参顺序

先确认机械零点：把云台摆到机械中位，`Robot.Gimbal.Small_Yaw_Rel_Deg` 必须接近 0。当前代码常量是 `-114.514deg`，而 README 9.1 仍保留旧值 `-171.21deg`；坐标不对时任何 STA 参数都没有意义。

1. **静止/零输出**：目标 0，k2=0。看 `Debug_Yaw_STA_Correction` 是否安静、`Debug_Yaw_STA_Output` 是否有毛刺。有可听抖振/电流毛刺 → 先把 `phi` 加到 5，或把 k1 降到 250；不要先动输出斜率。
2. **小阶跃 ±0.5/±1/±2deg**：看 2% settling、过冲和稳态误差。过冲/振荡 → 降 k1 或 lambda；反应慢/发飘 → 加 lambda（每次 3~5/s），再看 k1。
3. **中阶跃 ±5/±10/±20deg**：看是否触发 ±77 回收；若大误差明显没劲，把 k1 加到 450~600，每次加 50，重点看 0.5~1deg 是否开始抖。
4. **跟踪**：用分配器/遥控做 ±30deg、0.5~2Hz 往返，观察 `S`、`Q`、`TargetRateLimited` 和相位滞后；目标斜坡被裁时再考虑提高 `target_rate_limit`，但不要超过 750。
5. **抗扰**：手推 2~5deg、轻敲底盘，比较回位时间和旧 P-P 的 A/B；这一步决定 lambda/k1 的最终取舍。
6. **慢补偿**：k2 从 0 加到 30（静差/摩擦大约 500raw、想 10~20s 补掉），观察 `Compensation` 是否长期顶在 2000；顶住说明偏置超模型或 k2 太大。反向换向时若 z 卸载太慢，可把 k2 加到 50~90，但要复测过冲。
7. **极限/回收**：命令 ±70deg，再手动推到 |rel|>77，确认回收仍按 P-P 向内、退出后 STA 冷启动平滑；不要为了“让 STA 也管回收”而删掉这层。
8. **待机/使能**：反复进出待机，确认一个零电流周期 + 冷启动没有电流冲击；检查 `Debug_Yaw_STA_Flags` 首拍只有 `ColdStart`，不应出现 `SlewLimited` 之外的异常。

建议验收：±1~±3deg 阶跃过冲 <10~15%，2% settling <150~250ms；静止无持续抖振；正常保持时 z 不饱和；大动作不误触发回收；相同目标序列下与旧 P-P 做 A/B。

---

## 6. 风险与限制

1. **没有速度硬上限**：STA 输出的是电流，`s` 里的速度项只做阻尼，不限制机械速度。目标斜坡（1.3deg/2ms）和 ±77 回收仍是主要保护；不要把 STA 当成速度环。
2. **z 的慢积分**：k2=30~90raw/s 意味着补 500raw 偏置要 5~17s；它适合摩擦/线缆偏置，不适合快速负载变化。`z_max=2000` 是硬边界，不要为了“更有劲”随意加大。
3. **堵转/障碍物积 windup**：轴被障碍物顶住（仍在 ±73 内）时，误差持续、c 可能不足以饱和总输出，z 会慢慢积到 2000；障碍解除后有释放冲击。当前靠 `z_max` 和回收状态机兜底；若实机有这种工况，再加“|e| 大且 |omega| 持续很小”的 z 冻结。
4. **背隙/低速换向**：sqrt 项在零点附近很软，通常比带死区的 P 更安静；但背隙较大时可能出现低速爬行。先降 k1 或加 phi，不要用大电流硬顶。
5. **回收仍用旧 P-P**：如果只改 STA 参数而回收行为异常，先查回收的 3000raw/200raw/30dps 和 ±77 判据，不要怀疑 STA。
6. **串口 PID 0/1**：STA 模式下只影响回收和编译回退；正常闭环调参请改 `Gimbal_Tune::YAW_STA_*` 并重新编译。
7. **VOFA**：2026-11-28 扩展为 43 路，I0～I30 保持原顺序，I31～I42 的定义见第 10 节；上位机固定列数脚本需同步更新。
8. **文档漂移**：README 9.1 的机械中位/±37/±39 等旧值与当前代码的 `-114.514deg`/±73/±77 不一致；以代码和实测为准，本文不复述旧限位。
9. **双YAW follow/cruise**：STA 改变了小YAW跟随动态，分配器的 follow 进入/退出判据（17deg 窗口、52deg 启动等）需要重新跑一遍；本次没有修改分配器参数，但实机验证不能只看单轴阶跃。

---

## 7. 涉及文件

| 文件 | 改动 |
|---|---|
| `User_Files/3_Robot/Gimbal/rbt_gimbal.h` | `YAW_USE_LINEAR_STA`、`YAW_STA_*` 参数、`Debug_Yaw_STA_*` 直变量 |
| `User_Files/3_Robot/Gimbal/Gimbal_Motor/rbt_gimbal_motor.h` | `Struct_Gimbal_Yaw_Control_Output`、`Class_Linear_STA` 成员、`Init_Control/Reset_Control/Calculate_Control` |
| `User_Files/3_Robot/Gimbal/Gimbal_Motor/rbt_gimbal_motor.cpp` | STA 实现、`Output()` 记录 `Last_Output_Raw`、`Init()` 清零 |
| `User_Files/3_Robot/Gimbal/rbt_gimbal.cpp` | `Init` 组装配置；正常分支 STA；sync/回收/待机/禁止输出处复位；调试量发布 |
| `User_Files/5_Task/task_config.cpp` | 串口 PID 0/1 作用范围注释 |
| `tests/yaw_sta/linear_sta_yaw_test.cpp` | 主机侧参数/冷启动/斜率/限幅/复位/异常输入测试 |

---

## 8. 构建与测试

固件（已有 `build/Debug` 配置）：

```powershell
cmake --build .\build\Debug --parallel 4
```

主机侧 STA 参数测试（MinGW g++；若 PowerShell 直接调用 g++ 报 DLL 缺失，用 cmd 显式设置 PATH）：

```powershell
cmd /c "set PATH=C:\msys64\mingw64\bin;C:\Windows\system32;C:\Windows & g++ -std=c++11 -O2 -Wall -Wextra -I <工程>\User_Files\1_Middlleware\2_Algorithm\STA <工程>\tests\yaw_sta\linear_sta_yaw_test.cpp <工程>\User_Files\1_Middlleware\2_Algorithm\STA\alg_linear_sta.cpp -o <临时目录>\yaw_sta_host_test.exe"
```

测试覆盖：1deg/5deg/20deg/100deg 的 c 曲线与斜率、边界层 q、650dps 目标前馈、700dps 限幅、冷启动 z=0、复位清 z、NaN/非法 dt 失败关闭。该测试只验证算法内核与参数契约，**不验证机械稳定性**；实机仍需按第 5 节做阶跃/抗扰/回收测试。

---

## 9. 回退

把 `rbt_gimbal.h` 的 `YAW_USE_LINEAR_STA` 改成 `false` 并重新编译即可回到原 P-P；`Class_Linear_STA` 仍会编译但正常分支不会调用。回收/待机行为在两种模式下完全一致。

## 10. 小 YAW 调试遥测（2026-11-28）

本次只增加观测：不改变 STA 参数、控制周期、输出限幅或控制分支。原 I0～I30 保留，I8/I9 为小 YAW 目标/反馈角（deg），I10/I11 为控制速度目标/反馈（deg/s）；I22/I23 仍属于 Pitch。

专用 VOFA 流以 10ms 为发送尝试周期（100Hz），旧多组调试流仍为 50ms。UART6 为 921600、8N1；实际采样间隔以 I39 为准，不能用波特率推算。DMA 忙时丢弃本次样本，保持非阻塞。

| 通道 | 含义 | 单位/说明 |
|---|---|---|
| I31 | 小 YAW reference_speed | deg/s，目标角差分经限幅后的前馈 |
| I32 | s | deg/s，速度目标减反馈速度 |
| I33 | correction | raw，K1 即时项，已经过 correction_limit |
| I34 | compensation | raw，慢补偿 z |
| I35 | requested | raw，总输出限幅/斜率限制前请求 |
| I36 | output | raw，STA 限制后指令；不是电机实测电流，也不证明 CAN 已送达 |
| I37 | STA flags | 算法位掩码，见下表 |
| I38 | 小 YAW 控制状态 | 独立状态位掩码，见下表 |
| I39 | 采样时刻 | HAL 毫秒 tick 的低 24 位，16,777,216ms 回绕 |
| I40 | 遥测尝试序号 | 从 0 开始，低 16 位，每次尝试加 1，包括失败尝试 |
| I41 | Tx_Busy_Count | 本次提交前的忙计数，低 16 位 |
| I42 | Tx_Error_Count | 本次提交前的错误计数，低 16 位 |

上述字段与原通道在同一个短临界区内复制，恢复中断后才格式化/提交 DMA。STA 快照每个云台周期先清零，仅执行 STA 分支时填入；待机切换也立即清空。回收、回零、P-P 或禁止控制时不能把 I31～I37 的零值解释为“误差已经为零”。

**I37 算法状态**：1=Active，2=即时修正限幅，4=总输出限幅，8=输出变化率限制，16=补偿候选值触及限幅，32=同步预装受限，64=无效输入/配置，128=冷启动，256=目标差分速度限幅。多个标志可同时存在；例如 9 表示 Active+变化率限制。flags 是快照，不是两次上报间所有事件的累计，短事件可能漏采。

**I38 控制状态**（各位独立，使用按位与判断）：

| 掩码 | 含义 |
|---|---|
| 1 | 待机 |
| 2 | 回零过程 |
| 4 | 越界回收过程 |
| 8 | 回收故障 |
| 16 | 小 YAW 反馈就绪 |
| 32 | 小 YAW 控制已同步 |
| 64 | 本周期逻辑允许小 YAW 输出 |
| 128 | STA 快照带 Active 标志 |
| 256 | 编译配置允许本地小 YAW 电机输出 |
| 512 | 双 YAW 目标接管已 Armed |

状态位不能代替真实电机电流或 CAN 成功发送反馈。例如 64/256 只表示逻辑许可/编译开关，不能证明电机已经执行指令。

时间差按 `(本次I39 - 上次I39 + 16777216) % 16777216` 计算；序号/计数差按模 65536 计算。保持这些数在 float 精确整数范围内，避免长时间运行后毫秒精度丢失。序号跳号提示未成功记录的发送尝试；I41/I42 可帮助区分固件发送忙/错误，但不能识别所有上位机丢失。计数是提交前值，当前失败会在后续成功帧中体现。重启后需分段分析。

边界层归一化量可由 `q=clamp(I32/YAW_STA_BOUNDARY_DPS,-1,1)` 还原；位置误差为 I8-I9。TARGET_RATE_LIMIT 只约束 I31，不约束 I10 中另外叠加的 lambda×误差。100Hz 遥测仍不能排除更高频抖动，若需捕获每个控制周期，应另做 2ms RAM 记录。
