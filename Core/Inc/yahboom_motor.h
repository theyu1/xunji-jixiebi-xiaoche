/**
  ******************************************************************************
  * @file    yahboom_motor.h
  * @brief   亚博智能 4 路编码器电机驱动板（USART6: PC6/PC7, 115200 8N1）驱动
  ******************************************************************************
  * 通信协议（全双工无锁，彻底告别 I2C1 阻塞与冷启动锁死）：
  *   - 发送：$mtype:1# / $deadzone:1100# / $upload:1,0,0# / $pwm:m1,m2,m3,m4#
  *   - 接收：$MAll:m1,m2,m3,m4#（中断环形缓冲实时解析累计编码器脉冲，跳过故障 M3）
  ******************************************************************************
  */

#ifndef __YAHBOOM_MOTOR_H__
#define __YAHBOOM_MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "chassis_pins.h"
#include "usart.h"
#include <stdint.h>

#define CHASSIS_MOTOR_COUNT     4U
#define CHASSIS_DUTY_MAX        1000   /* 逻辑速度满量程 ±1000‰（安全映射到 ±1200 + 死区 1100） */

typedef enum
{
  CHASSIS_FL = 0,   /* 驱动板 M1：左前 */
  CHASSIS_FR = 1,   /* 驱动板 M3：右前（新电机四路反馈，三轮原路线里程计） */
  CHASSIS_RL = 2,   /* 驱动板 M2：左后 */
  CHASSIS_RR = 3    /* 驱动板 M4：右后 */
} Chassis_Wheel_t;

typedef struct
{
  uint8_t  enc_online;     /* 1=已持续收到驱动板 $MAll 编码器帧 */
  uint32_t rx_frames;
  uint32_t rx_errors;
  uint32_t rx_overflows;
  uint32_t tx_frames;
  int32_t  enc_total[4];   /* 原始累计脉冲 [0]=M1(FL), [1]=M2(RL), [2]=M3(FR), [3]=M4(RR) */
} YahboomMotor_Stats_t;

HAL_StatusTypeDef YahboomMotor_Init(void);
HAL_StatusTypeDef YahboomMotor_Reconfigure(void);
void              YahboomMotor_Update(void);
void              YahboomMotor_OnRxCplt(UART_HandleTypeDef *huart);
void              YahboomMotor_OnError(UART_HandleTypeDef *huart);

HAL_StatusTypeDef YahboomMotor_SetPwm4(int32_t fl, int32_t fr, int32_t rl, int32_t rr);
HAL_StatusTypeDef YahboomMotor_StopAll(void);

uint8_t           YahboomMotor_IsEncoderOnline(void);
HAL_StatusTypeDef YahboomMotor_ReadTotalEncoders3(int32_t *m1_fl, int32_t *m2_rl, int32_t *m4_rr);
uint32_t YahboomMotor_LastRxMs(void);
void YahboomMotor_DiscardRx(void);
const YahboomMotor_Stats_t *YahboomMotor_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* __YAHBOOM_MOTOR_H__ */
