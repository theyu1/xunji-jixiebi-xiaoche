/**
 * @file    agv_app.h
 * @brief   AGV 顶层统一任务状态机（无阻塞、无冗余误停、支持 CP2 前后视觉对正抓取）
 */
#ifndef __AGV_APP_H__
#define __AGV_APP_H__

#include <stdint.h>

typedef enum {
    ST_BOOT = 0,         /* 开机非阻塞配置底盘 + 机械臂解堵/使能/同步回零/清零 */
    ST_WAIT_START,       /* 等待车头 8 路压起点黑边 (0xFF) */
    ST_LEAVE_BOX,        /* 直行脱离起点黑框 */
    ST_TO_CP1,           /* 循迹驶向 CP1 横杠 */
    ST_BRAKE_CP1,        /* CP1 主动点刹停稳 */
    ST_CP1_TURN,         /* CP1 底座转向扫码侧 (小车1=-90°左转) */
    ST_CP1_SCAN,         /* CP1 等待 K230 扫码锁定颜色 */
    ST_CP1_HOME,         /* CP1 底座回正 0° */
    ST_DEPART_CP1,       /* 离开 CP1 横杠 */
    ST_CP1_TO_TURN90,    /* CP1 -> 过 90° 弯 */
    ST_TO_CP2,           /* 转弯后直道 -> CP2 横杠 */
    ST_BRAKE_CP2,        /* CP2 主动点刹停稳 */
    ST_CP2_TURN,         /* CP2 底座转向异侧取料 (+90°右转) */
    ST_CP2_ALIGN,        /* CP2 底盘前后视觉对正 (脉冲防过冲 + 停滞兜底) */
    ST_CP2_GRASP,        /* CP2 停稳正侧居中抓取并收回回正 */
    ST_DONE,             /* 任务完成，停车保持夹持 */
    ST_ESTOP = 99        /* PA0 物理急停 */
} Agv_State_t;

typedef struct {
    Agv_State_t state;
    uint8_t     target_color;   /* 1=红, 2=绿, 3=蓝 */
    int8_t      scan_side;      /* -1=左, +1=右 */
    int8_t      pick_side;      /* -1=左, +1=右 */
    uint8_t     grasp_step;
    int32_t     align_mm;       /* CP2 当前相对停车点的前后位移 (mm) */
    int16_t     align_dx_filt;  /* CP2 滤波后横向像素偏差 */
} Agv_Status_t;

extern volatile Agv_Status_t g_agv;

void AgvApp_Init(void);
void AgvApp_Step10ms(uint32_t now);
void AgvApp_FastPoll(uint32_t now);
void AgvApp_OnEstopKey(void);

#endif /* __AGV_APP_H__ */
