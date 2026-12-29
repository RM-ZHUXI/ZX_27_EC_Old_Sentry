/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : drv_tim.cpp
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
* @brief drv_tim.cpp
 */

#include "drv_tim.h"

// 内部静态数组，隐藏管理细节
static Struct_TIM_Manage_Object TIM_Manage_Objects[TIM_DEVICE_MAX_NUM];
static uint8_t Registered_Count = 0;

/**
 * @brief 注册并初始化定时器
 */
void TIM_Init(TIM_HandleTypeDef *htim, TIM_Call_Back Callback_Function)
{
    if (htim == nullptr || Callback_Function == nullptr) return;

    // 1. 检查是否已经注册过，若注册过则直接更新回调
    for (int i = 0; i < Registered_Count; i++)
    {
        if (TIM_Manage_Objects[i].Instance == htim->Instance)
        {
            TIM_Manage_Objects[i].Callback_Function = Callback_Function;
            return;
        }
    }

    // 2. 注册新定时器
    if (Registered_Count < TIM_DEVICE_MAX_NUM)
    {
        TIM_Manage_Objects[Registered_Count].Instance = htim->Instance;
        TIM_Manage_Objects[Registered_Count].Callback_Function = Callback_Function;
        Registered_Count++;

        // 自动开启定时器中断，减少应用层代码量
        HAL_TIM_Base_Start_IT(htim);
    }
}

/**
 * @brief 硬件定时器中断统一派发器
 * @note 裸机环境下，此函数由 HAL 库弱函数直接触发
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    // 初始化未完成前不进入逻辑，防止空指针异常
    if (!init_finished) return;

    // 线性搜索匹配 Instance 地址 (168MHz下 5~10次循环耗时 < 0.2us)
    for (int i = 0; i < Registered_Count; i++)
    {
        if (TIM_Manage_Objects[i].Instance == htim->Instance)
        {
            if (TIM_Manage_Objects[i].Callback_Function != nullptr)
            {
                // 执行对应的逻辑层函数 (如 Class_Robot::TIM_1ms_Calculate_Callback)
                TIM_Manage_Objects[i].Callback_Function();
            }
            return;
        }
    }
}