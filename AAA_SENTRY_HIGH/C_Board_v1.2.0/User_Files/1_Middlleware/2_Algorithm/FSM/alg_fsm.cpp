/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : alg_fsm.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "alg_fsm.h"

/**
 * @brief [CN] 初始化状态机 / [EN] Initialize FSM
 */
void Class_FSM::Init(uint8_t __Status_Number, uint8_t __Initial_Status) {
    // [CN] 边界检查，防止配置错误
    // [EN] Boundary check to prevent configuration errors
    if (__Status_Number > FSM_STATUS_MAX_LIMIT) __Status_Number = FSM_STATUS_MAX_LIMIT;
    Status_Number = __Status_Number;

    for (int i = 0; i < Status_Number; i++) {
        Status[i].Stage = FSM_Status_Stage_DISABLE;
        Status[i].Active_Tick = 0;
    }

    // [CN] 激活初始状态并触发进入钩子
    // [EN] Activate initial status and trigger entry hook
    Now_Status_Serial = __Initial_Status;
    Status[Now_Status_Serial].Stage = FSM_Status_Stage_ENABLE;
    On_Enter(Now_Status_Serial);
}

/**
 * @brief [CN] 状态切换 / [EN] State transition
 */
void Class_FSM::Set_Status(uint8_t Next_Status) {
    if (Next_Status >= Status_Number || Next_Status == Now_Status_Serial) return;

    // [CN] 1. 执行旧状态退出钩子 / [EN] 1. Execute old state exit hook
    On_Exit(Now_Status_Serial);
    Status[Now_Status_Serial].Stage = FSM_Status_Stage_DISABLE;
    Status[Now_Status_Serial].Active_Tick = 0;

    // [CN] 2. 切换状态 / [EN] 2. Switch state
    Now_Status_Serial = Next_Status;
    Status[Now_Status_Serial].Stage = FSM_Status_Stage_ENABLE;

    // [CN] 3. 执行新状态进入钩子 / [EN] 3. Execute new state entry hook
    On_Enter(Now_Status_Serial);
}

/**
 * @brief [CN] 时间片累加 / [EN] Accumulate active tick
 */
void Class_FSM::TIM_Calculate_PeriodElapsedCallback() {
    Status[Now_Status_Serial].Active_Tick++;
}
/* -------------------------------------------------------------------------- */
/* Board_IMU 状态机封装                                                        */
/* -------------------------------------------------------------------------- */

void Class_FSM_Board_IMU::Init()
{
    Auto_Calib_FSM.Init(Board_IMU_AutoCalib_Count, Board_IMU_AutoCalib_WaitBoot);
    Fusion_FSM.Init(Board_IMU_Fusion_Count, Board_IMU_Fusion_WaitSensor);
}

void Class_FSM_Board_IMU::TIM_Calculate_PeriodElapsedCallback()
{
    Auto_Calib_FSM.TIM_Calculate_PeriodElapsedCallback();
    Fusion_FSM.TIM_Calculate_PeriodElapsedCallback();
}

void Class_FSM_Board_IMU::Set_Auto_Calib_State(uint8_t state)
{
    Auto_Calib_FSM.Set_Status(state);
}

void Class_FSM_Board_IMU::Set_Fusion_State(uint8_t state)
{
    Fusion_FSM.Set_Status(state);
}
