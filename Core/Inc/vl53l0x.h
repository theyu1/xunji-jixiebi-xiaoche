/**
  ******************************************************************************
  * @file    vl53l0x.h
  * @brief   VL53L0X-V2 激光 ToF 测距避障驱动（I2C1: PB6=SCL, PB7=SDA, 地址 0x29）
  *          - 非阻塞 40ms 周期轮询（单次仅 ~0.3ms，绝不阻塞 100Hz 循迹主循环）
  *          - 提供全局 g_vl53l0x 结构体，可在 Keil Debug Watch 中实时查看距离与状态
  ******************************************************************************
  */

#ifndef __VL53L0X_H__
#define __VL53L0X_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define VL53L0X_I2C_ADDR            0x52U   /* 7-bit 0x29 左移 1 位 */
#define VL53L0X_MODEL_ID_EXPECT     0xEEU   /* 寄存器 0xC0 芯片 ID */
#define VL53L0X_POLL_PERIOD_MS      40U     /* 25 Hz 非阻塞轮询（匹配 33ms 激光预算） */
#define VL53L0X_RETRY_PERIOD_MS     500U    /* 未接线/离线时每 500ms 轻探一次，不拖慢主循环 */
#define VL53L0X_GATE_STOP_MM        500U    /* 低于此设定距离(500mm)停车等待闸杆抬起 */
#define VL53L0X_GATE_RESUME_MM      550U    /* 高于此距离(或抬杆超量程8190mm)恢复前进，50mm滞回防抖 */
#define VL53L0X_STOP_CONFIRM        2U      /* 连续 2 帧(80ms)小于设定值即停车 */
#define VL53L0X_RESUME_CONFIRM      3U      /* 连续 3 帧(120ms)大于设定值即继续前进 */

typedef struct
{
  uint8_t  online;          /* 1=I2C1 通信正常且已启动连续测距 */
  uint8_t  model_id;        /* 读自 0xC0，正常为 0xEE */
  uint8_t  valid;           /* 1=本次测距有效 (20..1800 mm) */
  uint8_t  obstacle_hit;    /* 1=连续 3 帧测距 <= VL53L0X_GATE_OBSTACLE_MM */
  uint16_t dist_mm;         /* 当前最新测距值 (mm)，无效/超量程时为 8190 */
  uint16_t filt_mm;         /* 平滑滤波后测距值 (mm) */
  uint32_t rx_count;        /* 累计成功读取帧数 */
  uint32_t err_count;       /* I2C 通信异常计数 */
} VL53L0X_Status_t;

/* 全局只读观测结构体：可直接在 Keil Watch 窗口输入 g_vl53l0x 实时观察 */
extern volatile VL53L0X_Status_t g_vl53l0x;

HAL_StatusTypeDef VL53L0X_Init(void);
void              VL53L0X_Update(void);
uint8_t           VL53L0X_IsOnline(void);
uint16_t          VL53L0X_GetDistanceMm(void);
uint8_t           VL53L0X_IsObstacleDetected(void);

#ifdef __cplusplus
}
#endif

#endif /* __VL53L0X_H__ */
