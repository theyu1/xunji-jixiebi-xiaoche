/**
 * @file    line_drv.h
 * @brief   全非阻塞 8-LP 循迹传感器驱动 + 居中/左缘/右缘阻尼双态 PD + CP2 前后对正控制
 */
#ifndef __LINE_DRV_H__
#define __LINE_DRV_H__

#include "main.h"
#include "app_config.h"
#include <stdint.h>

typedef enum {
    LINE_MODE_CENTER = 0,
    LINE_MODE_LEFT_EDGE,
    LINE_MODE_RIGHT_EDGE
} Line_TrackMode_t;

typedef struct {
    uint8_t  online;
    uint8_t  mask;            /* bit0=x1(左) .. bit7=x8(右), 1=黑线 */
    uint8_t  active_cnt;      /* 亮灯个数 0..8 */
    uint8_t  cluster_cnt;     /* 连续黑线簇个数 0..4 */
    uint8_t  all_black;       /* 1=(mask == 0xFF) */
    uint8_t  is_crossbar;     /* 1=单一实心宽黑簇(>=7路且覆盖左右侧: 0xFF/0x7F/0xFE，抗轻微偏心漏杠) */
    uint8_t  line_lost;       /* 1=(mask == 0x00) */
    uint8_t  is_single_line;  /* 1=单一连续簇且 1..6 路 */
    int16_t  error;           /* 居中偏差 -35..+35 (正=线在右/需右转) */
    uint32_t rx_frames;
} Line_Sensor_t;

extern volatile Line_Sensor_t g_line;

void    LineDrv_Init(void);
void    LineDrv_Update(uint32_t now);
void    LineDrv_OnRxCplt(UART_HandleTypeDef *huart);
void    LineDrv_OnRxError(UART_HandleTypeDef *huart);

void    LineDrv_ResetPid(void);
/* 单步居中循迹（兼容旧接口） */
int32_t LineDrv_FollowStep(int32_t base_speed, uint8_t approach);
/* 扩展单步循迹：支持居中/左缘/右缘追踪与丢线优先方向 */
int32_t LineDrv_FollowStepEx(int32_t base_speed, uint8_t approach,
                             Line_TrackMode_t mode, int8_t pref_lost_dir);
/* CP2 前后视觉微移单步控制：vx>0 前进带柔和贴线，vx<0 后退带编码器航向阻尼 */
void    LineDrv_AlignStep(int16_t vx_permille);

#endif /* __LINE_DRV_H__ */
