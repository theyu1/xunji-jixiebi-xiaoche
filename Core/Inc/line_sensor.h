/**
  ******************************************************************************
  * @file    line_sensor.h
  * @brief   八路循迹传感器统一感知层（等距对称权重 + 簇分解 + 几何特征）
  ******************************************************************************
  */

#ifndef __LINE_SENSOR_H__
#define __LINE_SENSOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "chassis_pins.h"
#include <stdint.h>

/* 串口模块板载 MCU 已做滤波，设为 1 保证高速入弯零滞后 */
#define LINE_SENSOR_STABLE_SAMPLES   1U
#define LINE_SENSOR_MAX_CLUSTERS     4U

typedef enum
{
  LINE_TRACK_CENTER = 0,          /* 居中追踪（多簇时选最贴近上一拍的簇） */
  LINE_TRACK_LEFT_EDGE,           /* 靠左贴边（多簇选最左簇，仅 >=7 路宽粘连取最左 3 路） */
  LINE_TRACK_RIGHT_EDGE           /* 靠右贴边（多簇选最右簇，仅 >=7 路宽粘连取最右 3 路） */
} LineSensor_TrackMode_t;

typedef struct
{
  uint8_t start;                  /* 簇起始探头下标 (0..7) */
  uint8_t end;                    /* 簇结束探头下标 (0..7) */
  uint8_t width;                  /* 簇宽度 (1..8) */
  int16_t center_err;             /* 簇中心偏差 (-35..+35，等距对称标度) */
} LineSensor_Cluster_t;

typedef struct
{
  uint8_t              raw_mask;
  uint8_t              mask;
  int16_t              error;          /* 全掩码加权偏差 (-35..+35) */
  uint8_t              active_count;
  uint8_t              line_lost;
  uint8_t              all_black;
  uint8_t              is_single_line;     /* 单簇且 1~6 路：实测 70mm 探头压 50mm 单线常亮 4~6 路 */
  uint8_t              is_centered_single; /* 纯净居中单线：单簇 1~6 路 且 最左x1/最右x8 同时为白(0) */
  uint8_t              left_outer_black;   /* 最左灯 x1 (bit0) 为黑 */
  uint8_t              right_outer_black;  /* 最右灯 x8 (bit7) 为黑 */
  uint8_t              is_crossbar;        /* 单簇实心 >=7 路且左右外侧(x1/x2 与 x7/x8)同时见黑 */
  uint8_t              link_ok;
  uint8_t              cluster_count;
  LineSensor_Cluster_t clusters[LINE_SENSOR_MAX_CLUSTERS];
} LineSensor_State_t;

void    LineSensor_Init(void);
void    LineSensor_Update(void);
uint8_t LineSensor_SelectError(const LineSensor_State_t *s,
                               LineSensor_TrackMode_t mode,
                               int16_t prev_err,
                               int16_t *err_out);
const LineSensor_State_t *LineSensor_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* __LINE_SENSOR_H__ */
