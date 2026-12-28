/**
 * @file    app_config.h
 * @brief   AGV 全局集中配置（所有现场可调参数仅改本文件，不改动任何硬件引脚）
 */
#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include <stdint.h>

/* ======================== 1. 任务与模式配置 ======================== */
#define AGV_CAR_MODE              1U    /* 1=小车1(CP1只左转-90°扫码 -> CP2右转+90°取料), 2=小车2(右扫左取) */
#define AGV_LOOP_MS               10U   /* 主控制周期 10 ms (100 Hz) */

/* ======================== 2. 亚博四路底盘驱动 (USART6: PC6/PC7) ======================== */
#define CHASSIS_MOTOR_TYPE        1U    /* 1 = 520 编码器电机 */
#define CHASSIS_MOTOR_DEADZONE    1320U /* 驱动板死区 */
#define CHASSIS_PWM_HW_MAX        1250  /* ±1000‰ 逻辑速度映射到 ±1250 串口 PWM */
#define CHASSIS_DUTY_MAX          1000  /* 逻辑速度满量程 ±1000‰ */
#define CHASSIS_ENC_TIMEOUT_MS    500U  /* 编码器离线判定时间 (ms)，离线自动降级不锁死 */

/* 单轮方向反转 (0=正常, 1=取反) */
#define CHASSIS_INV_M1_FL         0U
#define CHASSIS_INV_M2_RL         0U
#define CHASSIS_INV_M3_FR         0U
#define CHASSIS_INV_M4_RR         0U

/* 右前轮(M3/FR)慢速开环前馈补偿 */
#define CHASSIS_FR_TRIM_ENABLE    1U
#define CHASSIS_FR_TRIM_OFFSET    60    /* 静态偏置 (‰) */
#define CHASSIS_FR_TRIM_GAIN      100   /* 比例补偿 (‰ of |cmd|) */
#define CHASSIS_FR_TRIM_MIN_CMD   150   /* 低速淡入阈值 (‰) */
#define CHASSIS_FR_TRIM_MAX       360   /* 最大总补偿 (‰) */

/* 斜坡与过零死区保护 */
#define CHASSIS_SLEW_ACCEL        55    /* 加速斜坡 (‰ / 10ms) */
#define CHASSIS_SLEW_DECEL        110   /* 减速斜坡 (‰ / 10ms) */
#define CHASSIS_REV_DEAD_TICKS    3U    /* 过零换向死区 30 ms */

/* ======================== 3. 8-LP 循迹与路线参数 (UART4: PC10/PC11) ======================== */
#define LINE_UART_TIMEOUT_MS      350U  /* 超过 350 ms 无帧判链路暂时断开并停轮等待恢复 */
#define LINE_SENSOR_REVERSE       0U    /* 1=探头左右装反翻转 */
#define LINE_BLACK_VAL            0U    /* 0=压黑线亮灯, 1=白底 */

/* 起步与巡航速度 (‰) */
#define TRACK_START_BLACK_FRAMES  3U    /* 起点压黑框(0xFF)连续 3 帧(30 ms)即发车 */
#define TRACK_LEAVE_BOX_SPEED     660   /* 脱离起点黑框直行速度 */
#define TRACK_LEAVE_BOX_MAX_MS    750U  /* 脱离起点框最长直行保护 */
#define TRACK_CRUISE_SPEED        540   /* 正常巡航速度 */
#define TRACK_APPROACH_SPEED      300   /* 进站慢速对正速度 (CP1/CP2 直道) */
#define TRACK_DEPART_SPEED        600   /* 离站脱杠直行速度 */
#define TRACK_DEPART_MAX_MS       950U  /* 离站最长直行时间 */
#define TRACK_TURN_SLOWDOWN       440   /* 急弯降速量 */
#define TRACK_VX_MIN              200   /* 弯中最低前进速度 */
#define TRACK_TURN_MAX            900   /* 最大转向分量 Wz */
#define TRACK_INNER_MIN           (-520)/* 急弯内侧反转下限 */
#define TRACK_LOST_OUTER          680   /* 丢线寻线外侧速度 */
#define TRACK_LOST_INNER          (-460)/* 丢线寻线内侧速度 */
#define TRACK_LOST_STOP_MS        2500U /* 连续全白超 2.5 s 停轮等待 */

/* 双态阻尼 PD 参数 */
#define TRACK_ERR_DEADZONE        3
#define TRACK_PID_SOFT_THRESH     16
#define TRACK_PID_KP_SMALL        10
#define TRACK_PID_KP_LARGE        26
#define TRACK_PID_KD_STRAIGHT     16
#define TRACK_PID_KD_TURN         24
#define TRACK_YAW_DAMP_GAIN       36    /* 编码器物理航向阻尼增益 */
#define TRACK_YAW_DAMP_MAX        260

/* 里程计与横杠检查点 */
#define TRACK_ODO_REF_MM          1261  /* CP1->CP2 基准距离 (mm) */
#define TRACK_ODO_DEFAULT_TICKS   5460  /* 未标定前的默认脉冲/1261mm 标尺 */
#define TRACK_TURN90_YAW_MM       150   /* 90° 弯物理轮差阈值 (mm) */
#define TRACK_TURN90_WZ_ACCUM     2400  /* 编码器离线时的转向积分兜底 */
#define TRACK_CP_BRAKE_DEAD_MS    30U   /* 刹车前过零死区 */
#define TRACK_CP_BRAKE_MAX_MS     150U  /* 主动反接点刹上限 */
#define TRACK_CP_BRAKE_PWM        (-400)/* 点刹反接力度 */
#define TRACK_CP_SETTLE_MS        350U  /* 点刹完成后停稳静等时间 */

/* ======================== 4. 机械臂与夹爪参数 (USART3 PB10 / TIM3 PA6) ======================== */
#define ARM_ID_ROT                1U
#define ARM_ID_LOW                2U
#define ARM_ID_HIGH               3U
#define ARM_STEPS_PER_REV         3200.0f /* 200 * 16 细分 */
#define ARM_GEAR_RATIO            4.5f    /* 90T / 20T 同步带减速比 */
#define ARM_INV_ROT               1U
#define ARM_INV_LOW               0U
#define ARM_INV_HIGH              1U
#define ARM_LOW_MM                140.0f
#define ARM_HIGH_MM               140.0f
#define ARM_EE_MM                 126.0f

/* 关节软限位 (deg) */
#define ARM_ROT_MIN               (-110.0f)
#define ARM_ROT_MAX               ( 110.0f)
#define ARM_LOW_MIN               (-30.0f)
#define ARM_LOW_MAX               ( 70.0f)
#define ARM_HIGH_MIN              ( 35.0f)
#define ARM_HIGH_MAX              (145.0f)

/* 回零与运动速度 (温和加速度确保高力矩绝不丢步/触发堵转！) */
#define ARM_HOME_ENABLE_NEAR      1U      /* 1=开机三轴同步单圈就近回零(~0.7s), 0=仅使能并清当前位为零(~0.15s) */
#define ARM_HOME_VEL_RPM          40U     /* 同步就近回零转速 */
#define ARM_HOME_WAIT_MS          650U    /* 同步回零等待时长 */
#define ARM_YAW_VEL_RPM           42U     /* 底座 90° 旋转转速 (~1.7 s，力矩足不堵转) */
#define ARM_YAW_ACC               15U     /* 柔和加减速档位 (根治大惯量转不动90°) */
#define ARM_PICK_VEL_RPM          35U     /* 抓取伸出/升降转速 */
#define ARM_PICK_ACC              18U     /* 抓取柔和加速度 */
#define ARM_MOTION_MARGIN_MS      320U    /* 到位稳定裕量 (ms) */
#define ARM_TX_GAP_MS             12U     /* USART3 帧间静音保护间隔 (ms，非阻塞队列) */

/* CP2 正侧居中抓取坐标 (mm) */
#define ARM_PICK_APPROACH_R_MM    330.0f  /* 第一步越台悬停半径 (避免撞台面边沿) */
#define ARM_PICK_RADIUS_MM        385.0f  /* 抓取横向伸出距离 (原 330mm 短约 5cm，现加长至 385mm，可调范围 330~390) */
#define ARM_PICK_HOVER_Z_MM       120.0f  /* 越台悬停高度 */
#define ARM_PICK_MID_Z_MM         80.0f   /* 目标正上方过渡/提起高度 */
#define ARM_PICK_GRASP_Z_MM       15.0f   /* 夹取高度 (避开白色底座槽，稳夹方块中部) */

/* SG90 夹爪舵机角度与步进 */
#define GRIP_OPEN_DEG             90U
#define GRIP_CLOSE_DEG            28U
#define GRIP_STEP_MS              10U     /* 每 1° 非阻塞步进时间 (ms) */
#define GRIP_SETTLE_MS            200U

/* ======================== 5. 视觉与 CP2 底盘前后对正参数 (USART1 PA9/PA10) ======================== */
#define QR_SCAN_TIMEOUT_MS        15000U  /* CP1 扫码最长等待 */
#define CP2_ALIGN_SIGN            1       /* 前后方向符号：若越偏越远改为 -1 */
#define CP2_ALIGN_DEADBAND_PX     18      /* 居中容差 ±18 px (约 ±12 mm) */
#define CP2_ALIGN_PULSE_PX        65      /* <=65 px 采用点动微调 */
#define CP2_ALIGN_FAR_PX          120     /* >120 px 用较快蠕行 */
#define CP2_ALIGN_FAST_PWM        330     /* 远距蠕行 (‰) */
#define CP2_ALIGN_MID_PWM         290     /* 中距蠕行 (‰) */
#define CP2_ALIGN_JOG_PWM         290     /* 近距点动脉冲 (‰) */
#define CP2_ALIGN_SWEEP_PWM       290     /* 视野外扫寻速度 (‰) */
#define CP2_ALIGN_JOG_ON_MS       130U    /* 点动驱动时间 */
#define CP2_ALIGN_JOG_OFF_MS      150U    /* 点动停顿消模糊时间 */
#define CP2_ALIGN_SWEEP_MM        150     /* 未见色块时的前后扫寻范围 (mm) */
#define CP2_ALIGN_SWEEP_MS        1800U   /* 单程扫寻时间兜底 */
#define CP2_ALIGN_MAX_MM          240     /* 底盘前后最大硬限行程 (mm) */
#define CP2_ALIGN_TIMEOUT_MS      20000U  /* CP2 找色+对正总超时 */
#define CP2_ALIGN_LINE_KP         6       /* 前进对正柔和贴线增益 */
#define CP2_ALIGN_LINE_MAX        90

#endif /* __APP_CONFIG_H__ */
