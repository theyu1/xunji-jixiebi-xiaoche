/**
  ******************************************************************************
  * @file    chassis_pins.h
  * @brief   STM32F407VET6 麦轮底盘 + 亚博 4 路 UART6 电机驱动 + 8-LP UART4 循迹集中配置
  ******************************************************************************
  * 与现有机械臂工程 ARM.ioc 零冲突的硬件连接：
  *   - 机械臂 3x X42S 步进 : USART3 -> PB10(TX), PB11(RX)       [保留不动]
  *   - 平行软夹舵机 PWM    : TIM3_CH1 -> PA6                    [保留不动]
  *   - 一键回零按键        : EXTI0 -> PA0                       [保留不动]
  *   - 亚博 4 路电机驱动板 : USART6 -> PC6(TX)->驱动板RX, PC7(RX)<-驱动板TX, GND (115200 8N1, 5V悬空不接)
  *   - 亚博 8-LP 循迹模块  : UART4  -> PC10(TX)->模块RX, PC11(RX)<-模块TX, 5V, GND (115200 8N1)
  *   - 预留避障总线        : I2C1   -> PB6(SCL), PB7(SDA)       [空闲预留给 VL53L0X]
  *
  * 亚博 4 路电机驱动板官方车轮插口顺序：
  *   M1 = 左前轮 (FL)    M3 = 右前轮 (FR, 新电机编码器可用，本版本保留实测V4开环PWM)
  *   M2 = 左后轮 (RL)    M4 = 右后轮 (RR)
  ******************************************************************************
  */

#ifndef __CHASSIS_PINS_H__
#define __CHASSIS_PINS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ---------------- 一、亚博 4 路电机驱动板（USART6: PC6/PC7, 115200 8N1） ---------------- */
#define YAHBOOM_MOTOR_TYPE            1U          /* $mtype:1# -> 1=520电机 */
#define YAHBOOM_MOTOR_DEADZONE        1320U       /* $deadzone:1320# -> 破 2x 载重静摩擦且不导致直道过冲 */
#define YAHBOOM_MOTOR_PWM_HW_MAX      1250        /* ±1000‰ -> ±1250（叠加死区 1320 后最高 2570/3600=71.4%，护 18650 且稳态增益适中） */
#define YAHBOOM_MOTOR_ENC_TIMEOUT_MS  550U        /* 超过 500 ms 无 $MAll 帧判为编码器离线 */
#define YAHBOOM_MOTOR_UPLOAD_RETRY_MS 500U        /* 离线期间每 500 ms 重发 $upload:1,0,0# */

/* 单轮前进方向修正（架空直行测试时，若某轮反转将对应项在 0/1 间切换） */
#define CHASSIS_FL_INVERT             0U          /* M1: 左前轮 */
#define CHASSIS_RL_INVERT             0U          /* M2: 左后轮 */
#define CHASSIS_FR_INVERT             0U          /* M3: 右前轮 */
#define CHASSIS_RR_INVERT             0U          /* M4: 右后轮 */

/* ---------------- 二、亚博 8-LP 八路循迹模块（UART4: PC10/PC11, 115200 8N1） ---------------- */
#define TRACK_SENSOR_COUNT            8U
#define TRACK_SENSOR_REVERSE          0           /* 1 = X1~X8 左右装反翻转 */
#define TRACK_UART_DIGITAL_CMD        "$0,0,1#"   /* 开启数字量持续上报 */
#define TRACK_UART_BLACK_VALUE        0U          /* 0 = 压到黑线（蓝灯亮），1 = 白底 */
#define TRACK_UART_TIMEOUT_MS         300U        /* 超过 300 ms 无合法帧判为链路断开 */
#define TRACK_UART_CMD_RETRY_MS       300U        /* 离线期间每 300 ms 重发使能命令 */

#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_PINS_H__ */
