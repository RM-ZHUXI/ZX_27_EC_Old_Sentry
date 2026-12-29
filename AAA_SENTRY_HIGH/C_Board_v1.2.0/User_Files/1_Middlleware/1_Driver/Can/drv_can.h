/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : drv_can.h
  * @brief          : CAN总线驱动头文件。定义用于管理双CAN接口（CAN1/CAN2）的数据结构、外部变量及函数接口。
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      :
  * 1. 此文件声明了CAN通信所需的管理结构体(Struct_CAN_Manage_Object)、接收回调函数类型(CAN_Call_Back)及所有全局缓冲区。
  * 2. 应用层需通过`CAN_Init`和`CAN_Send_Data`等接口与驱动交互，避免直接操作硬件寄存器。
  * 3. 所有`extern`声明的全局变量（如CANx_Manage_Object和Tx_Data数组）均在drv_can.c中定义。
  ******************************************************************************
  */
/* USER CODE END Header */

//
// Created by midori on 2025/8/22.
//

#ifndef C_BOARD_DRV_CAN_H
#define C_BOARD_DRV_CAN_H

#include "main.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief CAN接收的信息结构体
 *
 */
struct Struct_CAN_Rx_Buffer
{
    CAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
};

/**
 * @brief CAN通信接收回调函数数据类型
 *
 */
typedef void (*CAN_Call_Back)(Struct_CAN_Rx_Buffer *);

/**
 * @brief CAN通信处理结构体
 *
 */
struct Struct_CAN_Manage_Object
{
    CAN_HandleTypeDef *CAN_Handler;
    Struct_CAN_Rx_Buffer Rx_Buffer;
    CAN_Call_Back Callback_Function;
};

/* Exported variables ---------------------------------------------------------*/

extern bool init_finished;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

extern Struct_CAN_Manage_Object CAN1_Manage_Object;
extern Struct_CAN_Manage_Object CAN2_Manage_Object;

extern uint8_t CAN1_0x1fe_Tx_Data[];
extern uint8_t CAN1_0x1ff_Tx_Data[];
extern uint8_t CAN1_0x200_Tx_Data[];
extern uint8_t CAN1_0x2fe_Tx_Data[];
extern uint8_t CAN1_0x2ff_Tx_Data[];
extern uint8_t CAN1_0x3fe_Tx_Data[];
extern uint8_t CAN1_0x4fe_Tx_Data[];

extern uint8_t CAN2_0x1fe_Tx_Data[];
extern uint8_t CAN2_0x1ff_Tx_Data[];
extern uint8_t CAN2_0x200_Tx_Data[];
extern uint8_t CAN2_0x2fe_Tx_Data[];
extern uint8_t CAN2_0x2ff_Tx_Data[];
extern uint8_t CAN2_0x3fe_Tx_Data[];
extern uint8_t CAN2_0x4fe_Tx_Data[];

extern uint8_t CAN_Supercap_Tx_Data[];

/* Exported function declarations ---------------------------------------------*/

void CAN_Init(CAN_HandleTypeDef *hcan, CAN_Call_Back Callback_Function);

uint8_t CAN_Send_Data(CAN_HandleTypeDef *hcan, uint16_t ID, uint8_t *Data, uint16_t Length);



#endif //C_BOARD_DRV_CAN_H