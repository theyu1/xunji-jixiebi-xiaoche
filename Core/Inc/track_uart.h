/**
  ******************************************************************************
  * @file    track_uart.h
  * @brief   亚博 8-LP 八路循迹模块 UART4 (PC10/PC11) 串口通信与帧解析
  ******************************************************************************
  */

#ifndef __TRACK_UART_H__
#define __TRACK_UART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "chassis_pins.h"
#include <stdint.h>

/* 主循环每拍解析的完整帧，按先后顺序保存。rx_frames 为最后一帧序号。 */
#define TRACK_BATCH_CAP 8U
typedef struct
{
  uint8_t  raw_mask;
  uint8_t  online;
  uint32_t rx_bytes;
  uint32_t rx_frames;
  uint32_t rx_errors;
  uint32_t rx_overflows;
  uint32_t cmd_tx_count;
  uint32_t last_frame_ms;
  uint8_t  batch_count;
  uint8_t  batch[TRACK_BATCH_CAP];
  uint32_t batch_overflows;
} TrackUart_Stats_t;

void    TrackUart_Init(void);
void    TrackUart_Update(void);
void    TrackUart_OnRxCplt(UART_HandleTypeDef *huart);
void    TrackUart_OnError(UART_HandleTypeDef *huart);
uint8_t TrackUart_GetRawMask(void);
uint8_t TrackUart_IsOnline(void);
const TrackUart_Stats_t *TrackUart_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* __TRACK_UART_H__ */
