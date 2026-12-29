# AAA_SENTRY 上板 USB 通信与导航

## 切换链路

在 `User_Files/5_Task/task_config.h` 中找到标注“在此选择运行模式”的 `USER_TASK_USB_MODE`，选择一项并重新编译。默认保留单独自瞄。C 和 C++ 必须使用同一配置。

| USER_TASK_USB_MODE | 接收 | 发送 |
|---|---|---|
| `USER_TASK_USB_MODE_AIM_SP`（1，默认） | 旧 SP 自瞄，29 字节 | 原 SP 姿态，43 字节 |
| `USER_TASK_USB_MODE_NAV_V2`（0） | V2 导航 0x0402，17 字节 | 无业务上行 |
| `USER_TASK_USB_MODE_FUSION_V2`（2，未启用） | V2 导航 0x0402 和自瞄 0x0401 | V2 上行尚未定义，不混发 SP |

`USER_TASK_ENABLE_VISION_CALIBRATION=1` 时标定独占 USB，所有下行控制关闭。旧构建参数 `-DUSER_TASK_ENABLE_USB_AUTOAIM=0/1` 分别映射到单导航和单自瞄，不能与新的模式参数并用。USART1 保留 VOFA 调试。

NUC 直连上板原生 USB CDC。主机可设置 115200 8N1、无流控。每次只允许一个网关占用设备。旧版 15 字节导航累加和帧已停用，升级前请核对实际网关出帧。

## 导航下行 0x0402

所有多字节字段均为小端，浮点数为 IEEE-754 float32。收到完整帧后先校验 CRC，再按字节偏移解码。

| 字节 | 字段 | 约定 |
|---|---|---|
| 0 | header | A5 |
| 1–2 | cmd | 02 04 |
| 3–6 | vx | 大 YAW 前向，m/s |
| 7–10 | vy | 大 YAW 左向，m/s |
| 11–14 | vz | 大 YAW 角速度，暂沿用 rad/s、俯视逆时针为正 |
| 15–16 | crc16 | 前 15 字节的 CRC，低字节在前 |

保留原接收边界，vx、vy 各为 ±5 m/s，vz 为 ±3 rad/s。任一数值非有限或越界时拒绝整帧，不刷新导航时间。vz 进入 `Robot.NUC_Navigation.Vz_Rad_S` 和快照的 `big_yaw_rate_rad_s`。按 S1 下档无目标时手动云台的约定，当前只监测这个速度，不给大 YAW 下发新运动目标，也不将它用作底盘自转。上位机的速度单位、方向及参考系需在接入运动控制前核对。

全零测试向量（17 个二进制字节）为

```text
A5 02 04 00 00 00 00 00 00 00 00 00 00 00 00 2D 3A
```

## 自瞄与共享接收

单独自瞄保留旧 SP 的实际行为。fire_mode=0 释放，1 跟随并提出算法发射请求，2 为非法值。SP 上行和下行格式均未变。

整合模式下 0x0401 长 30 字节，前三字节为 A5 01 04。字节 3 为 mode，偏移 4、8、12、16、20、24 依次为 yaw、yaw_vel、yaw_acc、pitch、pitch_vel、pitch_acc，角度单位 rad。最后两字节是前 28 字节的 CRC。mode=0 立即释放，1 仅跟随，2 跟随并提出算法发射请求。保留原姿态有效性、S2 授权、待机和电机保护。速度与加速度经检查并缓存，控制仍使用现有角度目标。

两种 V2 帧都采用 CRC-16/MCRF4XX，初值 0xFFFF，反射多项式 0x8408，最终异或 0。ASCII `123456789` 校验值 0x6F91。USB 接收仅调用一个解析器，按命令码判长，支持跨回调拆包、粘包、前导噪声、载荷或 CRC 含 A5、未知命令与坏 CRC 后滑动重同步。单导航模式按整帧跳过合法 0x0401。USB 初始化或反初始化会清除半帧和有效数据。

导航超过 100 ms 无合法 0x0402 即离线，自瞄超过 80 ms 无合法目标帧即释放。两路分别计时。网关无心跳，主机必须避免积压旧指令。超时按 MCU 收到有效帧的时间计算，另有控制周期和 CAN 传输延迟。

## DR16 与 CAN2

| S1 | 底盘 | 无有效目标 | 有有效目标且当前链路支持自瞄 |
|---|---|---|---|
| UP | 小陀螺，可叠加枪口系平移 | 巡航（默认宏开启） | 自瞄优先 |
| MIDDLE | 枪口系手动 | 手动云台 | 自瞄优先 |
| DOWN | 大 YAW 系导航 | 手动云台 | 自瞄优先 |

S1 DOWN 在单独自瞄模式也请求导航。该模式不接收导航，底盘进入 NAV_WAIT，云台继续工作。切回 MIDDLE 才恢复手动底盘。标定模式保持原手动回退。S2 上档关闭发射，中档仅允许滚轮，下档锁滚轮并仅允许有效的算法请求。遥控失联仍进入整机待机。

- 0x310 每 10 ms 同帧发送整机状态和底盘模式。0 手动，1 自转，2 导航。
- 0x314 每 10 ms 发送 8 字节。前两轴沿用原内部符号，分别为 -vx × 1000、-vy × 1000，单位 mm/s。字节 4–5 仍表示底盘自转速度，V2 固定为零。字节 6 的 bit0 为导航来源在线，bit1 为授权请求，bit2 为大 YAW 参考系。字节 7 为板间帧序号。
- 下板每 1 ms 仲裁。遥控和自转使用大 YAW 相对底盘角加小 YAW 相对角。导航只使用大 YAW 相对底盘角。切离 DOWN 后立即忽略旧导航请求。
- 导航等待时下板撤销轮电流，车辆仍可能滑行。合法零速度帧可保持底盘闭环，两者的实车响应不同。

## 检查与回归

先隔离执行器输出，仅观察 `Robot.NUC_Communication` 的 `USB_Byte_Count`、`CRC_Error_Count`、`Unknown_Command_Count`、`Aim_Valid_Count`，以及 `Robot.NUC_Navigation` 的 `Valid_Frame_Count`、`Value_Error_Count`、`Data_Age_Ms`、`Online` 和三轴数值。检查 `BoardLink_Debug_Info.Tx_Nav` 的状态与第三轴，确认下板 `BoardLink_Chassis_Command_Source` 在无数据的 DOWN 档进入 NAV_WAIT。

从上板工程根目录运行桌面测试，需要 Python 和主机 g++。

```powershell
python tests/nuc_navigation/run_tests.py
python tests/cruise/run_tests.py --high-root . --low-root ../../AAA_SENTRY_LOW --build build/usb_v2_verify/host
python tests/cruise/run_vision_takeover_tests.py --high-root . --low-root ../../AAA_SENTRY_LOW --build build/usb_v2_verify/host
```

桌面测试不能验证真实 USB 时延、接线、机械方向和停机距离。
