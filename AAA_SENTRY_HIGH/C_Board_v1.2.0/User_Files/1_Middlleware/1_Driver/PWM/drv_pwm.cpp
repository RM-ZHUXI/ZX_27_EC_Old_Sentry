/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : drv_pwm.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "drv_pwm.h"

void PWM_Init(TIM_HandleTypeDef *htim, uint32_t Channel) {
    if (htim == nullptr) return;
    HAL_TIM_PWM_Start(htim, Channel);
}

void PWM_Set_Compare(TIM_HandleTypeDef *htim, uint32_t Channel, uint32_t Compare) {
    __HAL_TIM_SET_COMPARE(htim, Channel, Compare);
}