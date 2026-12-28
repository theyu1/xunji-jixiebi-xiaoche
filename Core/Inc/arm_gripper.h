#ifndef __ARM_GRIPPER_H
#define __ARM_GRIPPER_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/**
 * @file    arm_gripper.h
 * @brief   第4轴 SG90 夹爪舵机驱动（基于 TIM3_CH1 / PA6 50Hz PWM）
 * @note    16 MHz 时钟下 TIM3 配置 PSC=15, ARR=19999 -> 1 tick = 1 us, 周期 20000 us (50 Hz)
 *          0° = 500 us, 90° = 1500 us, 180° = 2500 us
 */

/* ===================== SG90 脉宽与安全限位参数 ===================== */
#define GRIPPER_PULSE_MIN_US    500U    /* 0° 对应高电平脉宽 (us) */
#define GRIPPER_PULSE_MAX_US    2500U   /* 180° 对应高电平脉宽 (us) */

/* 夹爪机械软限位（装上夹爪后按实测微调，防止打齿/堵转烧舵机） */
#define GRIPPER_MIN_DEG         10.0f   /* 允许的最小角度 */
#define GRIPPER_MAX_DEG         170.0f  /* 允许的最大角度 */

/* 常用动作角度（标定完 40x40x40mm 方块后把实测角度填到这里） */
#define GRIPPER_HOME_DEG        90.0f   /* 装舵盘归中角（90°中位） */
#define GRIPPER_OPEN_DEG        90.0f   /* 夹爪张开角（能轻松套入 40mm 方块） */
#define GRIPPER_CLOSE_DEG       28.0f  /* 夹爪夹紧角（刚好夹稳且舵机不发“滋滋”堵转声） */

/**
 * @brief 初始化并启动 SG90 夹爪 PWM，同时转到初始归中角 (GRIPPER_HOME_DEG)
 * @param htim     定时器句柄（如 &htim3）
 * @param channel  PWM 通道（如 TIM_CHANNEL_1）
 */
void Arm_Gripper_Init(TIM_HandleTypeDef *htim, uint32_t channel);

/**
 * @brief 直接设置高电平脉宽（单位：微秒 us，范围 500 ~ 2500）
 */
void Arm_Gripper_SetPulseUs(uint16_t pulse_us);

/**
 * @brief 设置夹爪目标角度（单位：度，自动限制在 GRIPPER_MIN_DEG ~ GRIPPER_MAX_DEG）
 */
void Arm_Gripper_SetAngle(float angle_deg);

/**
 * @brief 平滑缓动到目标角度（避免瞬间猛抽，适合精细夹取）
 * @param target_deg  目标角度
 * @param step_ms     每 1° 延时毫秒数（建议 8~15 ms）
 */
void Arm_Gripper_MoveSmooth(float target_deg, uint16_t step_ms);

/**
 * @brief 一键张开夹爪
 */
void Arm_Gripper_Open(void);

/**
 * @brief 一键闭合夹紧
 */
void Arm_Gripper_Close(void);

/**
 * @brief 关闭 PWM 输出（让舵机彻底卸力松弛，防长期堵转发热）
 */
void Arm_Gripper_Relax(void);

/**
 * @brief 获取当前设定的夹爪角度
 */
float Arm_Gripper_GetAngle(void);

#endif /* __ARM_GRIPPER_H */
