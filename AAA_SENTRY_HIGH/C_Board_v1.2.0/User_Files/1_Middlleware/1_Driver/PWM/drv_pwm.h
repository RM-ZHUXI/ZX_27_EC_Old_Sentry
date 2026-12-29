/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : drv_pwm.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef DRV_PWM_H
#define DRV_PWM_H

#include "stm32f4xx_hal.h"

/**
 * @brief PWM通道管理对象
 */
struct Struct_PWM_Manage_Object {
    TIM_HandleTypeDef *htim;
    uint32_t Channel;      // TIM_CHANNEL_1, 2, ...
};

/**
 * @brief 初始化PWM并启动
 */
void PWM_Init(TIM_HandleTypeDef *htim, uint32_t Channel);

/**
 * @brief 设置比较寄存器值 (CCR)
 */
void PWM_Set_Compare(TIM_HandleTypeDef *htim, uint32_t Channel, uint32_t Compare);

#endif