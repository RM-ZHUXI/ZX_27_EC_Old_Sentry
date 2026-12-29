/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Task_Callback.h
  * @brief          : 用户 CAN 回调与 1ms 周期任务声明。
  * @author         : CHAOS
  * @date           : 2026/4/21
  * @version        : v1.1
  ******************************************************************************
  * @attention      : 板间通信实体已收口至 4_Interaction/ita_board_link.*。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef C_BOARD_TASK_CALLBACK_H
#define C_BOARD_TASK_CALLBACK_H

#include "drv_can.h"
#include "ita_board_link.h"

void Can1_Callback(Struct_CAN_Rx_Buffer *Can_RxMessage);
void Can2_Callback(Struct_CAN_Rx_Buffer *Can_RxMessage);
void Task1ms_TIM3_Callback(void);

/* [双YAW改进 2026-07-31]
 * 新增：CLion可直接监视的小YAW 0x205接收计数与末帧tick；仅用于诊断，不参与控制。 */
extern volatile uint32_t Can1_Rx_Small_Yaw_Count;
extern volatile uint32_t Can1_Rx_Small_Yaw_Last_Tick;

/* CAN1 接收诊断：用于判断拨弹盘是“总线没包”还是“没有 0x207 反馈”。 */
uint32_t User_Task_Get_CAN1_Rx_Total_Count(void);
uint32_t User_Task_Get_CAN1_Rx_Feeder_Count(void);
uint32_t User_Task_Get_CAN1_Rx_Friction_Left_Count(void);
uint32_t User_Task_Get_CAN1_Rx_Friction_Right_Count(void);
uint32_t User_Task_Get_CAN1_Rx_Board_Link_Count(void);
uint32_t User_Task_Get_CAN2_Rx_Board_Link_Count(void);  // 板间通信已切到 CAN2，调试时优先看这个计数
uint16_t User_Task_Get_CAN1_Rx_Last_StdId(void);
uint8_t User_Task_Get_CAN1_Rx_Last_DLC(void);
uint32_t User_Task_Get_CAN1_Rx_Last_Tick(void);

#endif //C_BOARD_TASK_CALLBACK_H
