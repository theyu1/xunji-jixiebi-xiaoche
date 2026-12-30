/**
 * @file    esp_link.h
 * @brief   全非阻塞 ESP32-S3 双向通信模块（USART2: PA2=TX, PA3=RX, 115200 8N1）
 */
#ifndef __ESP_LINK_H__
#define __ESP_LINK_H__

#include "main.h"
#include <stdint.h>

void EspLink_Init(void);
void EspLink_Update(uint32_t now);
void EspLink_OnRxCplt(UART_HandleTypeDef *huart);
void EspLink_OnRxError(UART_HandleTypeDef *huart);

#endif /* __ESP_LINK_H__ */
