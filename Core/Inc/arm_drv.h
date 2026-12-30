/**
 * @file    arm_drv.h
 * @brief   全非阻塞三轴 Emm_V5.0 步进机械臂 + SG90 夹爪驱动（USART3 PB10 + TIM3 PA6）
 *          - 内置非阻塞指令队列与帧间静音间隔，零 HAL_Delay
 *          - 底座 0°<->±90° 走单轴直达 + 自动清堵转保护 + 温和加速度，根治“转不动 90°”
 */
#ifndef __ARM_DRV_H__
#define __ARM_DRV_H__

#include "main.h"
#include "app_config.h"
#include <stdint.h>

typedef struct {
    float rot_deg;   /* 底座 0°=正前, +90°=右, -90°=左 */
    float low_deg;   /* 大臂 0°=竖直向上 */
    float high_deg;  /* 小臂 90°=水平向前 */
} Arm_Joints_t;

typedef struct {
    uint8_t  ready;       /* 1=开机使能/回零/清零全部完成 */
    uint8_t  busy;        /* 1=正在执行机械臂或夹爪动作 */
    uint8_t  grip_deg;    /* 当前夹爪设定角度 */
    int16_t  yaw_deg;     /* 当前逻辑底座角度 */
    int16_t  low_deg;     /* 当前逻辑大臂角度 (deg, 0°=竖直向上) */
    int16_t  high_deg;    /* 当前逻辑小臂角度 (deg, 90°=水平向前) */
    uint8_t  tx_pending;  /* 非阻塞发送队列待发条数 */
} Arm_State_t;

extern volatile Arm_State_t g_arm;

void    ArmDrv_Init(void);
void    ArmDrv_Update(uint32_t now);
void    ArmDrv_StartBootInit(uint32_t now); /* 非阻塞：解堵 -> 使能 -> 同步就近回零 -> 清逻辑零点 */
void    ArmDrv_EmergencyStop(void);
void    ArmDrv_StopHoldGrip(void); /* CP2中止在途动作时保持当前夹爪PWM */

/* 单轴平滑转底座到指定角度 (0 / +90 / -90)，自动清堵转保护 */
uint8_t ArmDrv_TurnYaw(int16_t target_yaw_deg, uint32_t now);
/* 三轴同步运动到末端圆柱坐标 (yaw_deg, r_mm, z_mm) */
uint8_t ArmDrv_MoveCyl(float yaw_deg, float r_mm, float z_mm, uint16_t rpm, uint8_t acc, uint32_t now);
/* 三轴同步回到当前 yaw 下的高位收拢姿态 (r=266, z=140) */
uint8_t ArmDrv_RetractHome(uint32_t now);

/* 非阻塞夹爪平滑开关 */
void    ArmDrv_GripperSet(uint8_t target_deg, uint32_t now);
void    ArmDrv_GripperRelax(void);

uint8_t ArmDrv_IsBusy(void);

#endif /* __ARM_DRV_H__ */
