/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_Vofa.cpp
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
 * @file Vofa.cpp
 * @brief VOFA FireWater协议通信类实现
 * @version 1.0
 * @date 2025-11-21
 */

#include "mod_Vofa.h"
#include "drv_usart.h"  // 包含drv_usart驱动头文件
#include <cstdio>
#include <cstring>

mod_Vofa Vofa_Debug_Object;

void mod_Vofa::Init(UART_HandleTypeDef* huart) {
    uart_handle_ = huart;
}

// [Pitch反馈观测 2026-10-11] 独立非阻塞FireWater路径，旧接口保持不变；拒绝截断帧，忙时保留DMA缓冲。
HAL_StatusTypeDef mod_Vofa::TrySendData(const float* channels, int count) {
    if (uart_handle_ == nullptr || uart_handle_->hdmatx == nullptr || channels == nullptr || count <= 0 || count > Max_Channels) {
        ++Tx_Error_Count;
        return HAL_ERROR;
    }
    if (uart_handle_->gState != HAL_UART_STATE_READY) {
        ++Tx_Busy_Count;
        return HAL_BUSY;
    }
    size_t len = 0;
    for (int i = 0; i < count; ++i) {
        const size_t available = sizeof(tx_buffer_) - len;
        const int written = snprintf(tx_buffer_ + len, available, i == 0 ? "%.6f" : ",%.6f", channels[i]);
        if (written < 0 || static_cast<size_t>(written) >= available) {
            ++Tx_Error_Count;
            return HAL_ERROR;
        }
        len += static_cast<size_t>(written);
    }
    tx_buffer_[len++] = '\n'; // snprintf预留的终止符位置替换为换行，按长度发出。
    const HAL_StatusTypeDef result = HAL_UART_Transmit_DMA(uart_handle_, reinterpret_cast<uint8_t*>(tx_buffer_), static_cast<uint16_t>(len));
    if (result == HAL_OK) ++Tx_Accepted_Count;
    else if (result == HAL_BUSY) ++Tx_Busy_Count;
    else ++Tx_Error_Count;
    return result;
}

void mod_Vofa::SendData(float* channels, int count) {
    char buffer[256];
    int len = 0;
    
    // 构造CSV格式字符串（符合FireWater协议）
    for (int i = 0; i < count; i++) {
        if (i == 0) {
            len += snprintf(buffer + len, sizeof(buffer) - len, "%.6f", channels[i]);
        } else {
            len += snprintf(buffer + len, sizeof(buffer) - len, ",%.6f", channels[i]);
        }
        
        // 防止缓冲区溢出
        if (len >= (int)sizeof(buffer) - 10) {
            break;
        }
    }
    
    // 添加换行符（FireWater协议要求）
    len += snprintf(buffer + len, sizeof(buffer) - len, "\n");
    
    // 发送数据 (使用drv_usart驱动)
    HAL_UART_Transmit(uart_handle_, (uint8_t*)buffer, len, HAL_MAX_DELAY);
}

void mod_Vofa::SendDataWithLabel(const char* label, float* channels, int count) {
    char buffer[256];
    int len = 0;
    
    // 添加标签（可选）
    len += snprintf(buffer + len, sizeof(buffer) - len, "%s:", label);
    
    // 构造CSV格式字符串
    for (int i = 0; i < count; i++) {
        if (i == 0) {
            len += snprintf(buffer + len, sizeof(buffer) - len, "%.6f", channels[i]);
        } else {
            len += snprintf(buffer + len, sizeof(buffer) - len, ",%.6f", channels[i]);
        }
        
        // 防止缓冲区溢出
        if (len >= (int)sizeof(buffer) - 10) {
            break;
        }
    }
    
    // 添加换行符（FireWater协议要求）
    len += snprintf(buffer + len, sizeof(buffer) - len, "\n");
    
    // 发送数据 (使用drv_usart驱动)
    HAL_UART_Transmit(uart_handle_, (uint8_t*)buffer, len, HAL_MAX_DELAY);
}

void mod_Vofa::SendText(const char* text) {
    HAL_UART_Transmit(uart_handle_, (uint8_t*)text, strlen(text), HAL_MAX_DELAY);
}

void mod_Vofa::SendImageHeader(uint32_t imgId, uint32_t imgSize, uint32_t imgWidth, uint32_t imgHeight, uint32_t imgFormat) {
    char buffer[100];
    int len = snprintf(buffer, sizeof(buffer), "image:%lu,%lu,%lu,%lu,%lu\n", 
                       imgId, imgSize, imgWidth, imgHeight, imgFormat);
    HAL_UART_Transmit(uart_handle_, (uint8_t*)buffer, len, HAL_MAX_DELAY);
}

void mod_Vofa::SendImageData(uint8_t* data, uint32_t length) {
    HAL_UART_Transmit(uart_handle_, data, length, HAL_MAX_DELAY);
}
