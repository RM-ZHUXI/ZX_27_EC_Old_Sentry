/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : drv_tim.h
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
* @file drv_tim.h
 * @brief 定时器驱动管理层 - 裸机优化版
 */

#ifndef DRV_TIM_H
#define DRV_TIM_H

#include "stm32f4xx_hal.h"

// 定义系统最大管理的定时器数量
#define TIM_DEVICE_MAX_NUM 10

/**
 * @brief 定时器回调函数指针类型
 */
typedef void (*TIM_Call_Back)();

/**
 * @brief 定时器管理结构体
 */
struct Struct_TIM_Manage_Object
{
    TIM_TypeDef *Instance;      // 硬件寄存器基地址 (如 TIM3)
    TIM_Call_Back Callback_Function; // 对应的逻辑回调函数
};

// 声明初始化标记（在 main.cpp 中定义）
extern bool init_finished;
extern TIM_HandleTypeDef htim3;


/**
 * @brief 注册定时器及其回调函数
 * @param htim 定时器句柄
 * @param Callback_Function 回调函数指针
 */
void TIM_Init(TIM_HandleTypeDef *htim, TIM_Call_Back Callback_Function);

#endif