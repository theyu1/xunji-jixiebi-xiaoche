/**
 * @file    chassis_drv.h
 * @brief   全非阻塞亚博四路麦轮底盘驱动 + 三轮自标定里程计 + M3 慢轮补偿
 */
#ifndef __CHASSIS_DRV_H__
#define __CHASSIS_DRV_H__

#include "main.h"
#include "app_config.h"
#include <stdint.h>

typedef struct {
    uint8_t  config_done;      /* 1=开机初始化指令序列全部发送完毕 */
    uint8_t  enc_online;       /* 1=USART6 持续收到 $MAll 编码器帧 */
    uint8_t  odo_valid;        /* 1=三轮极性锁定，里程与角速度有效 */
    uint8_t  ref_calibrated;   /* 1=已在 CP2 完成 1261mm 脉冲标尺标定 */
    uint8_t  enc_fresh;        /* 1=本 10ms 周期收到了新 $MAll 帧 */
    uint32_t rx_frames;
    int32_t  enc_total[4];     /* M1(FL), M2(RL), M3(FR), M4(RR) 原始脉冲 */
    int32_t  last_d_fwd;       /* 本新帧有符号前行增量 (ticks) */
    int32_t  last_d_yaw;       /* 本新帧轮差增量 (左-右, 正=右转) */
    int32_t  enc_abs_sum;      /* 本新帧三轮脉冲绝对值和 */
    int32_t  yaw_rate_mms;     /* 滤波后的物理轮差角速度 (mm/s, 正=右转) */
    int32_t  total_dist_ticks; /* 总前行脉冲 */
    int32_t  signed_fwd_ticks; /* 累计有符号前行脉冲（含 CP2 后退与点刹） */
    int32_t  signed_yaw_ticks; /* 累计有符号轮差脉冲 */
    int32_t  ref_ticks;        /* CP1->CP2 1261mm 基准脉冲 */
    int32_t  cmd[4];           /* 当前斜坡后逻辑指令 FL/FR/RL/RR */
    int16_t  fr_dyn_trim;      /* 右前轮直道自适应残余补偿 */
    uint32_t stall_ms;
    int16_t  stall_boost;
} Chassis_State_t;

extern volatile Chassis_State_t g_chassis;

void    Chassis_Init(void);
void    Chassis_Update(uint32_t now);
void    Chassis_OnRxCplt(UART_HandleTypeDef *huart);
void    Chassis_OnRxError(UART_HandleTypeDef *huart);

void    Chassis_Drive4(int32_t fl, int32_t fr, int32_t rl, int32_t rr);
void    Chassis_DriveRaw4(int32_t fl, int32_t fr, int32_t rl, int32_t rr); /* 点刹直发，不经斜坡 */
void    Chassis_Strafe(int32_t vy); /* 麦轮纯横向平移：vy>0 向右横移，vy<0 向左横移 */
void    Chassis_Stop(void);
void    Chassis_MecanumMix(int32_t vx, int32_t wz, int32_t *fl, int32_t *fr, int32_t *rl, int32_t *rr);
void    Chassis_StraightHold(int32_t *left, int32_t *right);
void    Chassis_AdaptFR(uint8_t allow, int32_t err_filt_x10);

void    Chassis_ZeroOdo(void);
void    Chassis_CalibrateRef(int32_t seg_ticks);
int32_t Chassis_TicksToMm(int32_t ticks);
int32_t Chassis_MmToTicks(int32_t mm);

#endif /* __CHASSIS_DRV_H__ */
