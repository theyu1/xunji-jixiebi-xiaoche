/**
 * @file    vision_link.h
 * @brief   全非阻塞 K230 视觉通信层（USART1: PA9/PA10，兼容 BB66/AA55 CRC16 协议）
 */
#ifndef __VISION_LINK_H__
#define __VISION_LINK_H__

#include "main.h"
#include <stdint.h>

typedef struct {
    uint8_t  mode;          /* 0=待机上报状态, 1=右扫QR, 2=左扫QR, 4=右找色, 5=左找色 */
    uint8_t  req_color;     /* mode 4/5 时请求的目标颜色 1=红 2=绿 3=蓝 */
    uint8_t  status_token;  /* mode 0 时上报给 K230 显示的当前阶段码 (0x80..) */
    uint8_t  seen;          /* 1=450ms 内收到有效目标帧 */
    uint8_t  color;         /* 识别到的颜色 1/2/3 */
    uint8_t  slot;          /* mode 4/5 识别到的工位号: 0=未识别, 1=画面左, 2=画面中, 3=画面右 */
    uint8_t  stable_cnt;    /* 连续一致帧计数 */
    int16_t  dx;            /* mode 4/5 查询颜色的绝对cx，0表示被遮挡 */
    int16_t  dy;            /* mode 4/5 单槽间距(px) */
    int16_t  bw;            /* mode 4/5 左邻锚点色号，S1为自身 */
    uint32_t rx_frames;     /* 当前模式累计有效帧 */
    uint32_t last_rx_ms;
} Vision_State_t;

extern volatile Vision_State_t g_vision;

void Vision_Init(void);
void Vision_SetMode(uint8_t mode, uint8_t color, uint32_t now);
void Vision_SetIdleToken(uint8_t status_token);
void Vision_Update(uint32_t now);
void Vision_OnRxCplt(UART_HandleTypeDef *huart);
void Vision_OnRxError(UART_HandleTypeDef *huart);

#endif /* __VISION_LINK_H__ */
