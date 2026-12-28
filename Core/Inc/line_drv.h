/**
 * @file    line_drv.h
 * @brief   全非阻塞 8-LP 循迹传感器驱动 + 简洁稳定的循迹/到站/前后对正控制
 */
#ifndef __LINE_DRV_H__
#define __LINE_DRV_H__

#include "main.h"
#include "app_config.h"
#include <stdint.h>

typedef struct {
    uint8_t  online;
    uint8_t  mask;            /* bit0=x1(左) .. bit7=x8(右), 1=黑线 */
    uint8_t  active_cnt;      /* 亮灯个数 0..8 */
    uint8_t  all_black;       /* 1=(mask == 0xFF) */
    uint8_t  line_lost;       /* 1=(mask == 0x00) */
    uint8_t  is_single_line;  /* 1=单一连续簇且 1..6 路 */
    int16_t  error;           /* 偏差 -35..+35 (正=线在右/需右转) */
    uint32_t rx_frames;
} Line_Sensor_t;

extern volatile Line_Sensor_t g_line;

void    LineDrv_Init(void);
void    LineDrv_Update(uint32_t now);
void    LineDrv_OnRxCplt(UART_HandleTypeDef *huart);
void    LineDrv_OnRxError(UART_HandleTypeDef *huart);

void    LineDrv_ResetPid(void);
/* 单步循迹控制：返回本拍施加的转向分量 wz；approach=1 为进站慢速平稳模式 */
int32_t LineDrv_FollowStep(int32_t base_speed, uint8_t approach);
/* CP2 前后视觉微移单步控制：vx>0 前进带柔和贴线，vx<0 后退带编码器航向阻尼 */
void    LineDrv_AlignStep(int16_t vx_permille);

#endif /* __LINE_DRV_H__ */
