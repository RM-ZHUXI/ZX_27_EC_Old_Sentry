/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : rbt_booster.h
  * @brief          : 发射机构控制类声明。
  * @date           : 2026/4/13
  * @version        : v1.2
  ******************************************************************************
  * @attention      : 目标：同一套控制架构下，只通过“调参数”适配相同构型的发射机构。
  *
  *                   控制流程固定为 4 个阶段：
  *                   1. 启动阶段（Spin-up）
  *                      - 目标转速斜坡上升；
  *                      - 左右轮允许独立启动补偿；
  *                      - 启动阶段同步补偿只负责“谁慢就补谁、谁快就压谁”；
 *                      - 只有两边都还处于启动段时才介入，避免拖到后半段造成二次加速。
  *
  *                   2. 稳态阶段（Run）
  *                      - 以速度 PI 为主；
  *                      - 少量前馈和左右独立 trim 只用于消除结构静差；
 *                      - 一旦已经过目标，这些“继续推”的项会自动退出；
  *                      - 稳态同步补偿只在两轮都已经接近目标后介入。
  *
  *                   3. 停机主刹车阶段（Stop Brake）
  *                      - 先固定大电流反向硬刹车；
  *                      - 然后中高速比例刹车。
  *
  *                   4. 停机收尾阶段（Final Catch）
  *                      - 小电流收尾，缩短小尾巴；
  *                      - 一旦接近 0 或已经轻微过零，立即释放，避免来回抽动。
  *
  *                   后续换“相同构型”的另一套发射机构时，优先只改本文件里的参数，
  *                   不再改控制逻辑。每组参数上方都写了“什么现象该调什么”。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef RBT_BOOSTER_H
#define RBT_BOOSTER_H

#include <stdint.h>
#include "rbt_booster_motor.h"
#include "Dji_2006.h"
#include "alg_PID.h"
#include "rbt_fire_delay.h"

class Class_Booster
{
public:
    void Init();
    void TIM_Calculate_PeriodElapsedCallback();
    void Update_Fire_Delay_Detection(bool friction_enabled);
    void On_Friction_Feedback(uint8_t wheel);
    Class_Fire_Delay Fire_Delay;

    Class_Booster_Motor_DJI_3508 Motor_Friction_Left;
    Class_Booster_Motor_DJI_3508 Motor_Friction_Right;
    Motor_Dji_2006 Motor_Feeder;

    Class_PID PID_Friction_Left;
    Class_PID PID_Friction_Right;
    Class_PID PID_Feeder;

    int16_t Target_Friction_Left = 0;
    int16_t Target_Friction_Right = 0;
    float Target_Feeder = 0.0f;

    float Target_Friction_Left_Command = 0.0f;
    float Target_Friction_Right_Command = 0.0f;
    float Friction_Left_Current_Command = 0.0f;
    float Friction_Right_Current_Command = 0.0f;

    uint16_t Friction_Stop_Kick_Remain_Debug = 0;
    uint8_t Friction_Stop_State_Right = 0;   // 0=释放 1=硬刹车 2=中高速刹车 3=低速收尾
    uint8_t Friction_Stop_State_Left = 0;    // 0=释放 1=硬刹车 2=中高速刹车 3=低速收尾

    bool Algorithm_Fire_Request = false; // mode=1选择算法拨弹；摩擦轮保险仍由S2控制。
    bool Fire_Insurance = false;
    bool Feeder_Locked = true;
    uint8_t Shoot_Flag = 0;

    /**
     * @brief 遥控器 wheel 归一化输入，范围建议 [-1, 1]。
     *
     * 说明：
     * - 该值由上层交互层（ita_robot.cpp）写入；
     * - 本类内部会再做一阶低通滤波；
     * - 只有在摩擦轮开启并延时达到 Friction_Enable_To_Feeder_Delay_ms 后，
     *   才允许用该值控制拨弹盘。
     */
    float Feeder_Wheel_Input = 0.0f;
    float Feeder_Wheel_Filtered = 0.0f;

    int16_t Shoot_Speed = 337;

    /**
     * @brief 拨弹盘 2006 目标转速，单位为“减速箱输出轴 rad/s”。
     *
     * 重要：Motor_Dji_2006 内部已经把 C610 反馈的转子 rpm 除以 36 并转成 rad/s，
     * 因此这里不能再填老工程那种 5000rpm 级别的转子速度。
     *
     * 参考老控制：SHOOT_FREQUENCY = -5000 是 C610 反馈的转子 rpm，
     * 换算到 M2006 P36 输出轴约为 5000 / 36 rpm = 14.5 rad/s。
     * 这里先取 15rad/s，约等于输出轴 143rpm，用于把拨弹速度明显降下来。
     */
    float Shoot_Frequency = 15.0f;

    /**
     * @brief 拨弹盘速度环最大输出电流，单位 A。
     *
     * C610 指令 10000 对应 10A；这里先限制到 2.2A，避免单独调拨弹时转速/冲击过大。
     * 如果 15rad/s 下拨弹无力，再小幅加到 2.6~3.0A。
     */
    float Feeder_Current_Max_A = 7.0f;

    /**
     * @brief 摩擦轮开启后，拨弹盘允许动作的延时（ms）。
     *
     * 调参建议：
     * - 若希望摩擦轮先稳定一点再拨弹：增大；
     * - 若希望更早允许拨弹：减小。
     */
    uint16_t Friction_Enable_To_Feeder_Delay_ms = 20;

    /**
     * @brief 遥控器 wheel 一阶低通滤波系数。
     *
     * 调参建议：
     * - 想让拨盘响应更直接：增大；
     * - 若拨盘抖动会引起误动作：减小。
     *
     * 建议范围：0.05 ~ 0.30（2ms 周期）。
     */
    float Feeder_Wheel_Filter_Alpha = 0.18f;

    /**
     * @brief 遥控器 wheel 判定阈值。
     *
     * 规则：
     * - 滤波后 > +Threshold：拨弹盘正向转；
     * - 滤波后 < -Threshold：拨弹盘反向转；
     * - 其余区域：停转。
     */
    float Feeder_Wheel_Threshold = 0.50f;

    /**
     * @brief 拨弹盘正方向符号。
     *
     * 说明：
     * - 若实际测试发现“wheel 正向时电机反转”，只改这里的符号；
     * - 1.0f 表示正 wheel -> 正速度；
     * - -1.0f 表示正 wheel -> 负速度。
     */
    float Feeder_Forward_Sign = -1.0f;

    /**************************************************************************/
    /* 基础目标与限幅参数                                                      */
    /**************************************************************************/
    /**
     * @brief 允许的最大摩擦轮目标转速（rpm）。
     *
     * 调参建议：
     * - 若目标本身会超过机构物理能力，就先降这里，不要靠 PID 硬顶。
     */
    float Friction_Speed_Max_RPM = 337.1f;

    /**
     * @brief 目标斜坡步长（rpm / 2ms）。
     *
     * 调参建议：
     * - 想让“开转”更快：增大它；
     * - 若一开就抽一下、带动云台晃：减小它。
     */
    float Friction_Target_Ramp_Step_RPM = 120.0f;

    /**
     * @brief 认为“已经基本到位”的误差窗口（rpm）。
     *
     * 调参建议：
     * - 启动阶段补偿退出太晚：减小；
     * - 启动阶段补偿退出太早：增大。
     */
    float Friction_Ready_Error_RPM = 10.0f;

    /**************************************************************************/
    /* 速度 PI 参数（换相同构型机构时，优先调这里而不是改逻辑）               */
    /**************************************************************************/
    /**
     * @brief 右轮速度 PI。
     *
     * 调参建议：
     * - 跟随慢：先小加 Kp；
     * - 稳态有静差：小加 Ki；
     * - 有明显来回摆动：先减 Ki，再减 Kp。
     */
    float Friction_Right_PID_Kp = 0.046f;   // 右轮现在对应原 ID8 参数
    float Friction_Right_PID_Ki = 0.024f;
    float Friction_Right_PID_I_Out_Max = 3.2f;

    /**
     * @brief 左轮速度 PI。
     *
     * 调参建议：
     * - 左轮比右轮偏慢：左轮 Kp/Ki 可以比右轮略大；
     * - 若左轮更容易过冲：反过来减一点。
     */
    float Friction_Left_PID_Kp = 0.048f;    // 左轮现在对应原 ID6 参数
    float Friction_Left_PID_Ki = 0.026f;
    float Friction_Left_PID_I_Out_Max = 3.0f;

    /**
     * @brief 运行态最大电流与启动态最大电流（A）。
     *
     * 调参建议：
     * - 想让启动更快：增大 Spinup_Max；
     * - 稳态已经够但电流太大：减小 Steady_Max；
     * - 若启动时机械冲击明显：优先减小 Spinup_Max 或目标斜坡。
     */
    float Friction_Current_Steady_Max = 9.5f;
    float Friction_Current_Spinup_Max = 19.0f;

    /**
     * @brief 进入“启动大电流阶段”的误差门限（rpm）。
     *
     * 调参建议：
     * - 启动大电流退出太早，导致中段发软：增大；
     * - 一直顶大电流，启动后半段太猛：减小。
     */
    float Friction_Spinup_Error_Threshold_RPM = 150.0f;

    /**************************************************************************/
    /* 启动阶段参数：解决“开启不够快、两边不同步”                             */
    /**************************************************************************/
    /**
     * @brief 启动阶段独立补偿。
     *
     * 调参建议：
     * - 某一侧启动总是偏慢：把该侧 Extra_Current 的绝对值调大；
     * - 某一侧启动总是偏快：把该侧 Extra_Current 的绝对值调小。
     *
     * 注意：
     * - 左轮目标本身是负转速，因此左轮“帮助它更快转起来”的补偿通常是负数；
     * - 右轮目标是正转速，因此右轮补偿通常是正数。
     */
    float Friction_Right_Spinup_Extra_Current = 1.80f;
    float Friction_Left_Spinup_Extra_Current = 1.80f;

    /**
     * @brief 启动独立补偿生效到哪一段速度为止（rpm）。
     *
     * 调参建议：
     * - 想让启动后半段也继续拉一把：增大；
     * - 后半段已经接近目标还在猛冲：减小。
     */
    float Friction_Spinup_Enable_RPM = 285.0f;

    /**
     * @brief 启动阶段同步补偿。
     *
     * 说明：
     * - 本补偿现在只在“两边都还没到位”时生效；
     * - 这样可避免其中一边已接近目标时，另一边还在追，结果把两边一起继续往上推。
     *
     * 调参建议：
     * - 开启时左右差得大：先小加 Kp 或 Max_Current；
     * - 开启中段出现互相拉扯：减小 Kp 或 Max_Current。
     */
    float Friction_Start_Sync_Kp = 0.150f;          // A / rpm
    float Friction_Start_Sync_Max_Current = 3.00f;  // A
    float Friction_Start_Sync_Enable_RPM = 0.0f;    // rpm

    /**************************************************************************/
    /* 稳态阶段参数：解决“到位后还差几 rpm”                                   */
    /**************************************************************************/
    /**
     * @brief 左右轮速度前馈。
     *
     * 调参建议：
     * - 某一侧总是需要 PI 很大才勉强跟上：加大该侧前馈；
     * - 一接近目标就容易继续冲过头：减小该侧前馈。
     */
    float Friction_Right_Feedforward_Gain = 0.0019f;      // A / rpm，右轮=ID8
    float Friction_Left_Feedforward_Gain = 0.0022f;       // A / rpm，左轮=ID6

    /**
     * @brief 左右轮稳态 trim。
     *
     * 调参建议：
     * - 稳态时某一侧总是慢 3~10 rpm：给那一侧加一点固定 trim；
     * - trim 只在接近目标的运行态生效，不影响停机。
     */
    float Friction_Right_Run_Trim_Current = 0.02f;
    float Friction_Left_Run_Trim_Current = 0.00f;

    /**
     * @brief 稳态同步补偿：只在两边都已经起来后，抹平最后的小静差。
     *
     * 调参建议：
     * - 稳态差值还有 3~8 rpm：小加 Kp 或 Max_Current；
     * - 稳态电流来回跳、带来抽动：减小 Kp 或 Max_Current。
     */
    float Friction_Run_Sync_Kp = 0.012f;           // A / rpm
    float Friction_Run_Sync_Max_Current = 0.35f;   // A
    float Friction_Run_Sync_Enable_RPM = 260.0f;   // rpm

    /**
     * @brief 目标方向符号。
     *
     * 说明：
     * - 若某一侧“目标给了但就是不转”，优先改这里；
     * - +1.0f 表示该侧目标按正转速建立；
     * - -1.0f 表示该侧目标按负转速建立。
     *
     * 当前这版默认将两侧都按 + 目标建立，适配你现在这套左右结构翻转后的安装。
     */
    float Friction_Right_Target_Sign = -1.0f;  // 右轮=ID8，沿用原 ID8 转向
    float Friction_Left_Target_Sign = 1.0f;    // 左轮=ID6，沿用原 ID6 转向

    /**
     * @brief 电流符号校正。
     *
     * 调参建议：
     * - 若某一侧“越控越快/越控越反”，先检查这里是不是方向错了。
     */
    float Friction_Right_Current_Sign = 1.0f;
    float Friction_Left_Current_Sign = 1.0f;

    /**
     * @brief 过目标后的小反向刹车参数。
     *
     * 说明：
     * - 只在已经明显超过目标、且仍在朝着更过的方向跑时介入；
     * - 用来消掉“到 300 后还冲到 330 再慢慢回落”的二次上扬。
     */
    float Friction_Overshoot_Clear_I_RPM = 4.0f;
    float Friction_Overshoot_Brake_Kp = 0.045f;
    float Friction_Overshoot_Brake_Max_Current = 2.00f;

    /**************************************************************************/
    /* 停机阶段参数：解决“停机不够快”和“小尾巴太长”                           */
    /**************************************************************************/
    /**
     * @brief 停机硬刹车电流、进入门限、保持到的速度、最长持续周期。
     *
     * 调参建议：
     * - 想让主刹车段更狠：增大 Kick_Current；
     * - 主刹车结束太早：减小 Kick_Hold_RPM 或增大 Kick_Cycles；
     * - 停机时冲击太大：反过来减小 Kick_Current。
     */
    float Friction_Stop_Kick_Current = 20.0f;
    float Friction_Stop_Kick_Enter_RPM = 220.0f;
    float Friction_Stop_Kick_Hold_RPM = 150.0f;
    uint16_t Friction_Stop_Kick_Cycles = 90;   // 2ms 周期下，90≈180ms

    /**
     * @brief 停机中高速刹车参数。
     *
     * 调参建议：
     * - 主刹车段结束后速度掉得太慢：加大 Soft_Brake_Kp；
     * - 中高速刹车时有明显抽动：减小 Soft_Brake_Kp。
     */
    float Friction_Current_Brake_Max = 20.0f;
    float Friction_Stop_Min_Brake_Current = 2.0f;
    float Friction_Stop_Hard_Brake_RPM = 70.0f;
    float Friction_Stop_Soft_Brake_Kp = 0.055f;  // A / rpm

    /**
     * @brief 停机低速收尾参数。
     *
     * 调参建议：
     * - 小尾巴太长：增大 Final_Catch_Kp 或 Final_Catch_Max_Current；
     * - 过零后反复小抽动：减小 Final_Catch_Kp / Max_Current，或增大 Release_RPM。
     */

    /**
     * @brief 停机同步补偿。
     *
     * 说明：
     * - 只在两边都还未过零、且都处于中高速减速时生效；
     * - 谁的绝对转速更大，就给谁多一点刹车，另一侧少一点刹车；
     * - 目标是让停下过程视觉上更同步，而不改变最终的零速释放逻辑。
     *
     * 调参建议：
     * - 停机过程中左右明显不同步：增大 Kp 或 Max_Current；
     * - 低速区开始互相拉扯：减小 Kp，或增大 Enable_RPM 让它更早退出。
     */
    float Friction_Stop_Sync_Kp = 0.060f;          // A / rpm
    float Friction_Stop_Sync_Max_Current = 2.20f;  // A
    float Friction_Stop_Sync_Enable_RPM = 18.0f;   // rpm

    float Friction_Stop_Final_Catch_Enter_RPM = 55.0f;
    float Friction_Stop_Final_Catch_Kp = 0.20f;      // A / rpm
    float Friction_Stop_Final_Catch_Max_Current = 3.80f;

    /**
     * @brief 释放门限与稳定判定。
     *
     * 调参建议：
     * - 已经接近 0 但还拖很久：适当增大 Release_RPM；
     * - 太早放掉导致还没停稳：减小 Release_RPM；
     * - Settled_Cycles 用来避免一进 0 附近就反复切状态。
     */
    float Friction_Stop_Release_RPM = 0.9f;
    uint8_t Friction_Stop_Settled_Cycles = 3;

protected:
    bool Prev_Fire_Insurance = false;
    /**
     * @brief 摩擦轮开启后的拨弹延时计数（2ms 周期）。
     *
     * 说明：
     * - Fire_Insurance 关闭时清零；
     * - Fire_Insurance 刚开启后开始累计；
     * - 达到 Friction_Enable_To_Feeder_Delay_ms 对应周期数后，
     *   才允许 wheel 滤波值真正控制 2006 拨弹盘。
     */
    uint16_t Friction_Enable_Delay_Count = 0;
    uint16_t Friction_Stop_Kick_Remain = 0;
    int8_t Friction_Stop_Entry_Sign_Right = 0;
    int8_t Friction_Stop_Entry_Sign_Left = 0;
    uint8_t Friction_Stop_Settle_Count_Right = 0;
    uint8_t Friction_Stop_Settle_Count_Left = 0;

    static float Clamp_Float(float value, float min_value, float max_value);
    static float Ramp_Towards(float now, float target, float step);
    static float Sign_Float(float value);
    static int8_t Sign_Int(float value);
};

#endif
