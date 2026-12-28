#ifndef __EMM_V5_H
#define __EMM_V5_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @file    emm_v5.h
 * @brief   张大头 Emm_V5.0 闭环步进电机 STM32 HAL 库 UART 驱动
 * @note    协议默认参数：波特率 115200，8N1，固定校验字节 0x6B
 *          默认 16 细分下，电机轴转一圈 = 200 * 16 = 3200 脉冲
 */

#define EMM_V5_CHECKSUM         0x6B
#define EMM_V5_BROADCAST_ADDR   0x00

/* 旋转方向 */
#define EMM_DIR_CW              0x00  /* 顺时针 */
#define EMM_DIR_CCW             0x01  /* 逆时针 */

/* 位置模式标志 */
#define EMM_POS_REL             false /* 相对位置模式 */
#define EMM_POS_ABS             true  /* 绝对位置模式 */

/* 回零模式 */
#define EMM_ORIGIN_NEAR         0x00  /* 单圈就近回零 */
#define EMM_ORIGIN_DIR          0x01  /* 单圈方向回零 */
#define EMM_ORIGIN_SENLESS      0x02  /* 多圈无限位碰撞回零 */
#define EMM_ORIGIN_ENDSTOP      0x03  /* 多圈有限位开关回零 */

/**
 * @brief 绑定用于控制张大头电机的 UART 句柄（如 &huart3）
 */
bool Emm_TxFailed(void);
void Emm_V5_Init(UART_HandleTypeDef *huart);

/**
 * @brief 电机使能控制 (0xF3 0xAB)
 * @param addr   电机地址 (1~255, 0为广播)
 * @param state  true=使能锁轴, false=失能松轴
 * @param snF    多机同步标志 (false=立即执行, true=等待同步触发)
 */
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF);

/**
 * @brief 速度模式控制 (0xF6)
 * @param addr   电机地址
 * @param dir    方向 (EMM_DIR_CW / EMM_DIR_CCW)
 * @param vel    速度 (0~5000 RPM)
 * @param acc    加速度档位 (0~255, 0为直接启动)
 * @param snF    多机同步标志
 */
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF);

/**
 * @brief 位置模式控制 (0xFD)
 * @param addr   电机地址
 * @param dir    方向 (EMM_DIR_CW / EMM_DIR_CCW)
 * @param vel    最大速度 (0~5000 RPM)
 * @param acc    加速度档位 (0~255, 0为直接启动，机械臂建议 10~50 软启停)
 * @param clk    脉冲数 (16细分下 3200 脉冲 = 电机转一圈)
 * @param raF    相对/绝对标志 (false=相对, true=绝对)
 * @param snF    多机同步标志 (false=立即执行, true=暂存等待同步命令)
 */
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc,
                        uint32_t clk, bool raF, bool snF);

/**
 * @brief 触发多机同步运动 (0xFF 0x66)
 * @param addr   一般传 0x00 (EMM_V5_BROADCAST_ADDR) 广播触发全部预置电机
 */
void Emm_V5_Synchronous_motion(uint8_t addr);

/**
 * @brief 立即停止 (0xFE 0x98)
 */
void Emm_V5_Stop_Now(uint8_t addr, bool snF);

/**
 * @brief 将当前位置清零 (0x0A 0x6D)
 */
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr);

/**
 * @brief 解除堵转保护 (0x0E 0x52)
 */
void Emm_V5_Reset_Clog_Pro(uint8_t addr);

/**
 * @brief 设置单圈回零的零点位置 (0x93 0x88)
 * @param addr   电机地址
 * @param svF    是否掉电保存 (true=永久保存到Flash, false=本次有效)
 */
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF);

/**
 * @brief 修改原点回零参数 (0x4C 0xAE)
 * @param addr    电机地址
 * @param svF     是否掉电保存 (false=本次有效, true=保存到Flash)
 * @param o_mode  回零模式 (EMM_ORIGIN_SENLESS = 2 为多圈无限位碰撞回零)
 * @param o_dir   回零方向 (EMM_DIR_CW / EMM_DIR_CCW)
 * @param o_vel   回零转速 (RPM，推荐 30~60，切忌太快)
 * @param o_tm    回零超时时间 (ms，如 10000)
 * @param sl_vel  无限位碰撞回零检测转速 (RPM，如 300)
 * @param sl_ma   无限位碰撞回零检测电流 (mA，必须小于电机 Ma_Limit，如 800~1400)
 * @param sl_ms   无限位碰撞回零检测时间 (ms，如 60)
 * @param potF    上电自动回零使能 (机械臂强烈建议 false，由STM32按顺序分轴触发)
 */
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode,
                                 uint8_t o_dir, uint16_t o_vel, uint32_t o_tm,
                                 uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF);

/**
 * @brief 触发回零 (0x9A)
 * @param o_mode 回零模式 (EMM_ORIGIN_*)
 */
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF);

/**
 * @brief 强制中断并退出回零 (0x9C 0x48)
 */
void Emm_V5_Origin_Interrupt(uint8_t addr);

#endif /* __EMM_V5_H */
