/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_Vofa.h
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
 * @file Vofa.h
 * @brief VOFA FireWater协议通信类头文件
 * @version 1.0
 * @date 2025-11-21
 */

#ifndef VOFA_H
#define VOFA_H

#include "stm32f4xx_hal.h"
#include <cstdint>

/**
 * @brief VOFA通信类
 * 实现VOFA FireWater协议的数据发送功能
 */
class mod_Vofa {
public:
    // Transport capacity; the active compact stream sends only 13 channels.
    static constexpr int Max_Channels = 52;
    /**
     * @brief 初始化VOFA通信
     * @param huart 使用的UART句柄
     */
    void Init(UART_HandleTypeDef* huart);
    
    /**
     * @brief 发送通道数据（浮点数）
     * @param channels 浮点数数组指针
     * @param count 通道数量
     * 符合FireWater协议格式: "ch0,ch1,ch2,...,chN\n"
     */
    void SendData(float* channels, int count);
    // [Pitch反馈观测 2026-10-11] 仅在主循环且独占TX时调用；DMA忙则丢本次样本，不等待，不复写在途缓冲。
    HAL_StatusTypeDef TrySendData(const float* channels, int count);
    volatile uint32_t Tx_Accepted_Count = 0; // HAL接受提交，不等于PC已收到。
    volatile uint32_t Tx_Busy_Count = 0;
    volatile uint32_t Tx_Error_Count = 0;
    
    /**
     * @brief 发送带标签的通道数据
     * @param label 数据标签
     * @param channels 浮点数数组指针
     * @param count 通道数量
     * 符合FireWater协议格式: "label:ch0,ch1,ch2,...,chN\n"
     */
    void SendDataWithLabel(const char* label, float* channels, int count);
    
    /**
     * @brief 发送文本信息
     * @param text 文本字符串
     */
    void SendText(const char* text);
    
    /**
     * @brief 发送图片前导帧（用于FireWater图片解析）
     * @param imgId 图片通道ID
     * @param imgSize 图片数据大小
     * @param imgWidth 图片宽度
     * @param imgHeight 图片高度
     * @param imgFormat 图片格式
     * 符合FireWater协议格式: "image:IMG_ID,IMG_SIZE,IMG_WIDTH,IMG_HEIGHT,IMG_FORMAT\n"
     */
    void SendImageHeader(uint32_t imgId, uint32_t imgSize, uint32_t imgWidth, uint32_t imgHeight, uint32_t imgFormat);
    
    /**
     * @brief 发送图片数据
     * @param data 图片数据指针
     * @param length 数据长度
     */
    void SendImageData(uint8_t* data, uint32_t length);
    
private:
    UART_HandleTypeDef* uart_handle_ = nullptr;
    // [Pitch反馈观测 2026-10-11] DMA要求发送完成前缓冲仍有效，不能使用栈内局部数组。
    // Bounded ASCII frame; TrySendData never overwrites active DMA.
    char tx_buffer_[1024] = {};
};

#endif // VOFA_H
