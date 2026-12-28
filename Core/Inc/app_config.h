/**
 * @file    app_config.h
 * @brief   AGV 全局集中配置（所有现场可调参数仅改本文件，不改动任何硬件引脚）
 */
#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include <stdint.h>

/* ======================== 1. 任务与模式配置 ======================== */
#define AGV_CAR_MODE              1U    /* 1=小车1(CP1只左转-90°扫码 -> CP2右转+90°取料 -> 走中间直道 -> 左切放料区1 -> 停车位1) */
#define AGV_ENABLE_POST_CP2       1U    /* 1=启用CP2之后完整地图(走中间路->放料->停车位), 0=仅测到CP2抓完停 */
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
#define TRACK_CRUISE_SPEED        560   /* 正常巡航速度 */
#define TRACK_APPROACH_SPEED      420   /* 进站稳态对正速度 (提高至 420 根治重载中途趴窝) */
#define TRACK_DEPART_SPEED        620   /* 离站脱杠直行速度 */
#define TRACK_DEPART_MAX_MS       950U  /* 离站最长直行时间 */
#define TRACK_TURN_SLOWDOWN       380   /* 急弯降速量 */
#define TRACK_VX_MIN              320   /* 弯中/进站最低前进速度 (绝不掉入静摩擦死区) */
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

/* ======================== 3.5 CP2 之后完整地图参数（走中间直道） ======================== */
#define TRACK_CENTER_SPEED        480   /* 中间直道稳态巡航速度 (‰) */
#define TRACK_EXIT_TURN_SPEED     460   /* CP3.5 切锁线后贴边稳态速度 (‰) */
#define TRACK_EXIT_PEEL_FAST      840   /* CP3.5 主动切锁线外侧轮速度 (‰) */
#define TRACK_EXIT_PEEL_REV       (-400)/* CP3.5 主动切锁线内侧轮反转 (‰) */
#define TRACK_CP3_STOP_MS         500U  /* CP3 横杠短停时间 (ms) */
#define TRACK_CP35_STOP_MS        500U  /* CP3.5(出口节点)短停时间 (ms) */
#define TRACK_ODO_YMERGE_MIN_MM   350   /* CP2->CP3 过弯后开始识别 Y 汇合口的最小里程 (mm) */
#define TRACK_ODO_POST_YMERGE_MM  100   /* 过 Y 口后再行 100mm 切居中慢速对正 CP3 */
#define TRACK_ODO_CP2_TO_CP3_MM   820   /* 未见 Y 口时的对正 CP3 兜底里程 (mm) */
#define TRACK_ODO_CP3_FORK_MM     280   /* 离开 CP3 前 280mm 过三岔口遇宽黑强制保直进入中间直道 */
#define TRACK_ODO_EXIT_SLOW_MM    1600  /* 中间直道累计 1600mm 接近出口汇合口与 CP3.5 时降速 */
#define TRACK_ODO_EXIT_BAR_MIN_MM 1850  /* 稳过出口三岔汇合口后认 CP3.5 横杠的最小里程 (mm) */
#define TRACK_ODO_EXIT_FB_MM      2500  /* CP3.5 未被常规门捕获时的兜底里程 (mm) */
#define TRACK_ODO_EXIT_YAW_MIN_MM 120   /* 切锁线最小物理轮差 (mm) */
#define TRACK_ODO_EXIT_YAW_MAX_MM 260   /* 切锁线最大物理轮差 (mm) */
#define TRACK_ODO_EXIT_SETTLE_MM  280   /* 切锁线后贴边稳态距离 (mm) */
#define TRACK_ODO_PARK_BAR_MIN_MM 150   /* 放料区过 90° 弯后武装终点停车位横杠的最小距离 (mm) */

/* 编码器离线/未标定时的时间兜底参数 (ms) */
#define TRACK_YMERGE_MIN_MS       900U
#define TRACK_POST_YMERGE_MS      280U
#define TRACK_CP2_TO_CP3_MIN_MS   3600U
#define TRACK_CP3_POST_TURN_MS    500U
#define TRACK_CP3_FORK_MS         800U
#define TRACK_EXIT_SLOW_MS        4400U
#define TRACK_EXIT_BAR_MIN_MS     5000U
#define TRACK_EXIT_FB_MS          7200U
#define TRACK_EXIT_ARC_MIN_MS     260U
#define TRACK_EXIT_ARC_MAX_MS     580U
#define TRACK_EXIT_ARC_TIMEOUT_MS 800U
#define TRACK_EXIT_SETTLE_MS      850U
#define TRACK_PARK_BAR_MIN_MS     450U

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
#define ARM_PICK_VEL_RPM          30U     /* 抓取伸出/升降转速 (385mm 远伸满力矩防堵转) */
#define ARM_PICK_ACC              12U     /* 抓取柔和加速度 */
#define ARM_MOTION_MARGIN_MS      320U    /* 到位稳定裕量 (ms) */
#define ARM_TX_GAP_MS             12U     /* USART3 帧间静音保护间隔 (ms，非阻塞队列) */

/* CP2 正侧居中抓取坐标 (mm) */
#define ARM_PICK_APPROACH_R_MM    330.0f  /* 第一步越台悬停半径 (避免撞台面边沿) */
#define ARM_PICK_RADIUS_MM        385.0f  /* 抓取横向伸出距离 (原 330mm 短约 5cm，现加长至 385mm，可调范围 330~390) */
#define ARM_PICK_HOVER_Z_MM       120.0f  /* 越台悬停高度 */
#define ARM_PICK_MID_Z_MM         80.0f   /* 目标正上方过渡/提起高度 */
#define ARM_PICK_GRASP_Z_MM       15.0f   /* 夹取高度 (避开白色底座槽，稳夹方块中部) */

/* CP4 放料区卸料坐标 (mm) */
#define ARM_DROP_ENABLE           1U      /* 1=到达 CP4 放料区自动转向伸臂放料, 0=仅短停后直接去停车位 */
#define ARM_DROP_RADIUS_MM        360.0f  /* 放料伸出半径 (可调范围 330~390) */
#define ARM_DROP_HOVER_Z_MM       120.0f  /* 放料悬停/抬起高度 */
#define ARM_DROP_Z_MM             25.0f   /* 放料释放高度 */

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
#define CP2_ALIGN_FAST_PWM        390     /* 远距蠕行 (‰，破静摩擦绝不趴窝) */
#define CP2_ALIGN_MID_PWM         350     /* 中距蠕行 (‰) */
#define CP2_ALIGN_JOG_PWM         360     /* 近距点动脉冲 (‰) */
#define CP2_ALIGN_SWEEP_PWM       360     /* 视野外扫寻速度 (‰，优先倒车找蓝块) */
#define CP2_ALIGN_JOG_ON_MS       130U    /* 点动驱动时间 */
#define CP2_ALIGN_JOG_OFF_MS      150U    /* 点动停顿消模糊时间 */
#define CP2_ALIGN_SWEEP_MM        200     /* 未见色块时的前后扫寻范围 (mm，足以覆盖最左侧蓝块) */
#define CP2_ALIGN_SWEEP_MS        2000U   /* 单程扫寻时间兜底 */
#define CP2_ALIGN_MAX_MM          280     /* 底盘前后最大硬限行程 (mm) */
#define CP2_ALIGN_TIMEOUT_MS      20000U  /* CP2 找色+对正总超时 */
#define CP2_ALIGN_LINE_KP         6       /* 前进对正柔和贴线增益 */
#define CP2_ALIGN_LINE_MAX        90
#define CP2_STRAFE_IN_MS          0U      /* 可选：若 385mm 仍差 2cm，可改 220U 启用麦轮侧移靠近再抓 */
#define CP2_STRAFE_PWM            420     /* 麦轮侧移力度 (‰) */

#endif /* __APP_CONFIG_H__ */
