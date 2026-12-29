/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : alg_fsm.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

/**
* @file alg_fsm.h
 * @brief Finite State Machine
 */

#ifndef ALG_FSM_H
#define ALG_FSM_H

#include "drv_math.h"

//Maintain consistency with max status limit
#define FSM_STATUS_MAX_LIMIT (10)

/**
 * @brief State stage enumeration
 */
enum Enum_FSM_Status_Stage {
    FSM_Status_Stage_DISABLE = 0,
    FSM_Status_Stage_ENABLE,
};

/**
 * @brief State structure
 */
struct Struct_FSM_Status {
    Enum_FSM_Status_Stage Stage;
    uint32_t Active_Tick; // Tick counter for state duration
};

/**
 * @brief Enhanced FSM Base Class
 */
class Class_FSM {
public:
    virtual ~Class_FSM() = default;

    /**
     * @brief Initialize FSM
     */
    void Init(uint8_t __Status_Number, uint8_t __Initial_Status = 0);

    /**
     * @brief Transition to new state
     */
    void Set_Status(uint8_t Next_Status);

    /**
     * @brief Core scheduler, call in Timer
     */
    virtual void TIM_Calculate_PeriodElapsedCallback();

    inline uint8_t Get_Now_Status() const { return Now_Status_Serial; }

protected:
    // State hooks, override in subclasses for specific actions
    virtual void On_Enter(uint8_t status) {} // Execute once on entry
    virtual void On_Exit(uint8_t status)  {} //Execute once on exit

    Struct_FSM_Status Status[FSM_STATUS_MAX_LIMIT];
    uint8_t Status_Number;
    uint8_t Now_Status_Serial = 0;
};


/* Board_IMU 通用状态编号：放在 middleware FSM 中，业务模块只读取状态，不再自己维护 magic number。 */
enum Enum_Board_IMU_AutoCalib_State : uint8_t
{
    Board_IMU_AutoCalib_WaitBoot = 0,
    Board_IMU_AutoCalib_WaitStill,
    Board_IMU_AutoCalib_Sampling,
    Board_IMU_AutoCalib_Done,
    Board_IMU_AutoCalib_WaitTemperature, // 4：保持原0~3编号，方便现有遥测兼容。
    Board_IMU_AutoCalib_Skipped, // 5：人为关闭开机校准，使用固定零偏。
    Board_IMU_AutoCalib_Count,
};

enum Enum_Board_IMU_Fusion_State : uint8_t
{
    Board_IMU_Fusion_WaitSensor = 0,
    Board_IMU_Fusion_WaitStill,
    Board_IMU_Fusion_Running,
    Board_IMU_Fusion_Fault,
    Board_IMU_Fusion_WaitCalibration, // 4：恒温静止校准未完成，不提供控制姿态。
    Board_IMU_Fusion_WaitTemperature, // 5：固定零偏模式仍需等待首次恒温。
    Board_IMU_Fusion_Count,
};

class Class_FSM_Board_IMU
{
public:
    void Init();
    void TIM_Calculate_PeriodElapsedCallback();

    void Set_Auto_Calib_State(uint8_t state);
    void Set_Fusion_State(uint8_t state);

    inline uint8_t Get_Auto_Calib_State() const { return Auto_Calib_FSM.Get_Now_Status(); }
    inline uint8_t Get_Fusion_State() const { return Fusion_FSM.Get_Now_Status(); }

private:
    Class_FSM Auto_Calib_FSM;
    Class_FSM Fusion_FSM;
};

#endif
