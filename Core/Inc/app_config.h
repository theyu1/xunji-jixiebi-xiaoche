/**
 * @file    app_config.h
 * @brief   AGV 全局集中配置（所有现场可调参数仅改本文件，不改动任何硬件引脚）
 */
#ifndef __APP_CONFIG_H__
#define __APP_CONFIG_H__

#include <stdint.h>

/* ======================== 1. 任务与模式配置 ======================== */
#define AGV_CAR_MODE              2U    /* 1U=小车1(上方产线)，2U=小车2(下方产线)，均走通道1，支持运行期安全切换 */
#define AGV_WAIT_WEB_START        1U    /* 1=上电后在起点静止等待网页选定模式并点击发车, 0=压起点黑框直接自动发车 */
#define AGV_ENABLE_POST_CP2       1U    /* 原 0U -> 1U：启用 CP2->CP3->中间直道->CP4放料->终点停车 */
#define AGV_LOOP_MS               10U   /* 主控制周期 10 ms (100 Hz) */

/* ======================== 2. 亚博四路底盘驱动 (USART6: PC6/PC7) ======================== */
#define CHASSIS_MOTOR_TYPE        1U    /* 1 = 520 编码器电机 */
#define CHASSIS_MOTOR_DEADZONE    1320U /* 驱动板死区 */
#define CHASSIS_PWM_HW_MAX        1850  /* 原 1250 -> 1850 (1320+1850=3170，保留驱动板安全余量) */
#define CHASSIS_DUTY_MAX          1000  /* 逻辑速度满量程 ±1000‰ */
#define CHASSIS_ENC_TIMEOUT_MS    500U  /* 编码器离线判定时间 (ms)，离线自动降级不锁死 */

/* 单轮方向反转 (0=正常, 1=取反) */
#define CHASSIS_INV_M1_FL         0U
#define CHASSIS_INV_M2_RL         0U
#define CHASSIS_INV_M3_FR         0U
#define CHASSIS_INV_M4_RR         0U

/* 右前轮(M3/FR)慢速开环前馈补偿 */
#define CHASSIS_FR_TRIM_ENABLE          0U     /* 关闭旧 M3 静态前馈与动态自适应补偿 */
#define CHASSIS_FR_TRIM_OFFSET    60    /* 静态偏置 (‰) */
#define CHASSIS_FR_TRIM_GAIN      100   /* 比例补偿 (‰ of |cmd|) */
#define CHASSIS_FR_TRIM_MIN_CMD   150   /* 低速淡入阈值 (‰) */
#define CHASSIS_FR_TRIM_MAX       360   /* 最大总补偿 (‰) */

/* 斜坡与过零死区保护 */
#define CHASSIS_SLEW_ACCEL        50    /* 原 55 -> 50：适配高标尺，防麦轮起步瞬间打滑 */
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
#define TRACK_TURN90_SPEED        380   /* 原 420 -> 380（1850 标尺下仍比原 V1 快约 1.22x，过 R300 弯更稳） */
#define TRACK_APPROACH_SPEED      300   /* 原 360 -> 300（实效约 1.23x，保压杠精度） */
#define TRACK_DEPART_SPEED        620   /* 离站脱杠直行速度 */
#define TRACK_DEPART_MAX_MS       950U  /* 离站最长直行时间 */
#define TRACK_TURN_SLOWDOWN       460   /* 加大急弯降速力度 */
#define TRACK_VX_MIN              190   /* 原 220 -> 190（急弯内扣更稳） */
#define TRACK_TURN_MAX            900   /* 最大转向分量 Wz */
#define TRACK_INNER_MIN           (-520)/* 急弯内侧反转下限 */
#define TRACK_LOST_OUTER          680   /* 丢线寻线外侧速度 */
#define TRACK_LOST_INNER          (-460)/* 丢线寻线内侧速度 */
#define TRACK_LOST_STOP_MS        2500U /* 连续全白超 2.5 s 停轮等待 */

/* 双态阻尼 PD 参数 */
#define TRACK_ERR_DEADZONE        3
#define TRACK_APPROACH_DEADZONE   1     /* 进站死区收紧至 ±1，细微歪斜立刻回正 */
#define TRACK_PID_SOFT_THRESH     16
#define TRACK_PID_KP_SMALL        10
#define TRACK_APPROACH_KP_SMALL   18    /* 进站软直道区比例增益提升，快速拉直车身 */
#define TRACK_PID_KP_LARGE        26
#define TRACK_PID_KD_STRAIGHT     16
#define TRACK_PID_KD_TURN         24
#define TRACK_YAW_DAMP_GAIN       36    /* 编码器物理航向阻尼增益 */
#define TRACK_YAW_DAMP_MAX        260

/* 里程计与横杠检查点 */
#define TRACK_ODO_REF_MM          1261  /* CP1->CP2 基准距离 (mm) */
#define TRACK_ODO_CP2_BAR_MIN_MM  860   /* CP1 之后至少前行 860mm 才武装 CP2 横杠，杜绝弯中斜压误停 */
#define TRACK_ODO_DEFAULT_TICKS   5460  /* 未标定前的默认脉冲/1261mm 标尺 */
#define TRACK_TURN90_YAW_MM       180   /* 90° 弯物理轮差阈值 (mm) */
#define TRACK_TURN90_WZ_ACCUM     2400  /* 编码器离线时的转向积分兜底 */
#define TRACK_CP_BRAKE_DEAD_MS    30U   /* 刹车前过零死区 */
#define TRACK_CP_BRAKE_MAX_MS     150U  /* 主动反接点刹上限 */
#define TRACK_CP_BRAKE_PWM        (-320)/* 配合 360 进站速度柔和点刹，减少麦轮甩尾 */
#define TRACK_CP_SETTLE_MS        350U  /* 点刹完成后停稳静等时间 */
#define TRACK_CROSSBAR_SQUARE_MS  180U  /* 压横杠偏斜(0x7F/0xFE)时主动摆正至 0xFF 的最长时长 (ms) */

/* ======================== 3.5 CP2 之后完整地图参数（走中间直道） ======================== */
#define TRACK_CENTER_SPEED        480   /* 中间直道稳态巡航速度 (‰) */
#define TRACK_EXIT_TURN_SPEED     370   /* 原 400 -> 370（实效约 1.37x） */
#define TRACK_EXIT_BIAS_MS        140U  /* 原 180U -> 140U（匹配更高出杠车速） */
#define TRACK_EXIT_BIAS_VX        300   /* 温和引导前速 (‰，内轮保持正转绝不原地甩尾) */
#define TRACK_EXIT_BIAS_WZ        220   /* 温和引导转向分量幅值 (‰，vx > wz 确保不反接内轮) */
#define TRACK_CP3_CONFIRM_FRAMES  3U    /* ST_CP2_TO_CP3 横杠连续确认帧数 (30ms)，过滤三岔口瞬态闪黑 */
#define TRACK_MID_FORK_GUARD_MS   250U  /* 中间直道连续双簇三岔口后的 CP3.5 防误触保护窗 (ms) */
#define TRACK_CP35_CONFIRM_FRAMES 3U    /* 中间直道 CP3.5 横杠连续确认帧数 (30ms)，确认期间微找平 */
#define TRACK_GATE_OBS_GUARD_MS   60U   /* 刚进中间直道时的极短避障启动窗 (ms)，消除原 280mm/800ms 盲区 */
#define TRACK_POST_GATE_GUARD_MM  150   /* 过完障碍物后短屏蔽里程 (mm)，防止障碍物后紧邻区误触 */
#define TRACK_POST_GATE_GUARD_MS  450U  /* 编码器离线时过完障碍物后的短屏蔽时间 (ms) */
#define TRACK_EXIT_PEEL_FAST      840   /* CP3.5 主动切锁线外侧轮速度 (‰) */
#define TRACK_EXIT_PEEL_REV       (-400)/* CP3.5 主动切锁线内侧轮反转 (‰) */
#define TRACK_CP3_STOP_MS         200U  /* 原 500U -> 200U */
#define TRACK_CP35_STOP_MS        200U  /* 原 500U -> 200U */
#define TRACK_ODO_YMERGE_MIN_MM   350   /* CP2->CP3 过弯后开始识别 Y 汇合口的最小里程 (mm) */
#define TRACK_ODO_POST_YMERGE_MM  100   /* 过 Y 口后再行 100mm 切居中慢速对正 CP3 */
#define TRACK_ODO_CP2_TO_CP3_MM   820   /* 未见 Y 口时的对正 CP3 兜底里程 (mm) */
#define TRACK_ODO_CP3_FORK_MM     280   /* 离开 CP3 前 280mm 过三岔口遇宽黑强制保直进入中间直道 */
#define TRACK_ODO_EXIT_SLOW_MM    1600  /* 中间直道累计 1600mm 接近出口汇合口与 CP3.5 时降速 */
#define TRACK_ODO_EXIT_BAR_MIN_MM 1850  /* 稳过出口三岔汇合口后认 CP3.5 横杠的最小里程 (mm) */
#define TRACK_ODO_EXIT_FB_MM      2500  /* CP3.5 未被常规门捕获时的兜底里程 (mm) */
#define TRACK_ODO_EXIT_YAW_MIN_MM 120   /* 切锁线最小物理轮差 (mm) */
#define TRACK_ODO_EXIT_YAW_MAX_MM 260   /* 切锁线最大物理轮差 (mm) */
#define TRACK_ODO_EXIT_SETTLE_MM  420   /* 切锁线贴边稳态兜底里程 (mm，覆盖 Y 岔口 + 90° 弯) */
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
#define TRACK_EXIT_SETTLE_MS      1300U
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
#define ARM_HOME_ENABLE_NEAR      1U      /* 1=开机三轴同步单圈就近回零(~1.2s), 0=仅使能并清当前位为零(~0.15s) */
#define ARM_HOME_VEL_RPM          40U     /* 同步就近回零转速 */
#define ARM_HOME_WAIT_MS          1200U   /* 同步回零等待时长 (180° 单圈最远需 ~950ms，留足裕量防未回正就被清零) */
#define ARM_YAW_VEL_RPM           42U     /* 底座 90° 旋转转速 (~1.7 s，力矩足不堵转) */
#define ARM_YAW_ACC               15U     /* 柔和加减速档位 (根治大惯量转不动90°) */
#define ARM_PICK_VEL_RPM          30U     /* 抓取伸出/升降转速 (385mm 远伸满力矩防堵转) */
#define ARM_PICK_ACC              12U     /* 抓取柔和加速度 */
#define ARM_MOTION_MARGIN_MS      320U    /* 到位稳定裕量 (ms) */
#define ARM_TX_GAP_MS             12U     /* USART3 帧间静音保护间隔 (ms，非阻塞队列) */

/* CP2 正侧居中抓取坐标 (mm) */
#define ARM_PICK_APPROACH_R_MM        330.0f  /* 第一步越台悬停半径 (避免撞台面边沿) */
#define ARM_PICK_RADIUS_CAR1_MM       380.0f  /* 小车1抓取横向伸出距离 (mm) */
#define ARM_PICK_EDGE_RETRACT_CAR1_MM 5.0f    /* 小车1两端位置抓取径向自动回退距离 (mm) */
#define ARM_PICK_RADIUS_CAR2_MM       380.0f  /* 小车2抓取横向伸出距离 (mm，独立可调) */
#define ARM_PICK_EDGE_RETRACT_CAR2_MM 5.0f    /* 小车2两端位置抓取径向自动回退距离 (mm，独立可调) */
#define ARM_PICK_EDGE_ALIGN_MM        50      /* |align_mm| >= 50mm 判定为位置1/位置3（两端物块） */
#define ARM_PICK_RADIUS_MM            ARM_PICK_RADIUS_CAR1_MM       /* 兼容保留 */
#define ARM_PICK_EDGE_RETRACT_MM      ARM_PICK_EDGE_RETRACT_CAR1_MM /* 兼容保留 */
#define ARM_PICK_HOVER_Z_MM       120.0f  /* 越台悬停高度 */
#define ARM_PICK_MID_Z_MM         80.0f   /* 目标正上方过渡/提起高度 */
#define ARM_PICK_GRASP_Z_MM       30.0f   /* 夹取高度 (避开白色底座槽，稳夹方块中部) */

/* CP4 放料区卸料坐标 (mm) */
#define ARM_DROP_ENABLE           1U      /* 1=到达 CP4 放料区自动转向伸臂放料, 0=仅短停后直接去停车位 */
#define ARM_DROP_RADIUS_MM        360.0f  /* 放料伸出半径 (可调范围 330~390) */
#define ARM_DROP_HOVER_Z_MM       120.0f  /* 放料悬停/抬起高度 */
#define ARM_DROP_Z_MM             25.0f   /* 放料释放高度 */

/* 避障停车机械臂抬升参数 */
#define ARM_OBSTACLE_LIFT_MM            60.0f  /* 避障停车时夹爪 Z 轴抬升高度 (mm) */
#define ARM_OBSTACLE_RESTORE_ON_RESUME  0U     /* 1=障碍解除恢复行驶时降回原高度, 0=保持抬升至下一动作 */

/* SG90 夹爪舵机角度与步进 */
#define GRIP_OPEN_DEG             90U
#define GRIP_CLOSE_DEG            25U     /* 夹爪抓紧角度 (由 28° 收紧至 25°) */
#define GRIP_STEP_MS              10U     /* 每 1° 非阻塞步进时间 (ms) */
#define GRIP_SETTLE_MS            200U

/* ======================== 5. CP2停稳采样与有界点动（直盯目标色块自身） ======================== */
#define QR_SCAN_TIMEOUT_MS              15000U
#define CP2_SLOTS_SPAN_MM               220    /* S1到S3的中心距 */
#define CP2_TARGET_CX_CAR1              360    /* 小车1夹爪正对目标块时，目标块自身在画面内的cx */
#define CP2_TARGET_CX_CAR2              335    /* 小车2夹爪正对目标块时，目标块自身在画面内的cx */
#define CP2_VIS_COMP_SIGN               1      /* 小车2后退时cx增大，前进时cx减小 */
#define CP2_PITCH_MIN_PX                95     /* 实测单槽像素跨度下限 */
#define CP2_PITCH_MAX_PX                210    /* 实测单槽像素跨度上限 */
#define CP2_PITCH_DEFAULT_PX            135    /* 兜底单槽像素跨度（实测约133px） */
#define CP2_ROI_WIDTH                   640    /* 与 K230/main.py 的 CP2_SLOT_W=640 一致 */
#define CP2_SLOT_CONFIRM_FRAMES         3U     /* 定工位连续确认帧数 */
#define CP2_SLOT_TIMEOUT_MS             2500U
#define CP2_VIS_TIMEOUT_MS              10000U
#define CP2_VIS_FRESH_MS                260U
#define CP2_VIS_LOST_MS                 1500U
#define CP2_VIS_DEADBAND_PX             10
#define CP2_VIS_SPREAD_PX               10
#define CP2_VIS_CONFIRM_FRAMES          3U
#define CP2_VIS_CONFIRM_MS              100U
#define CP2_MOVE_SETTLE_MS              150U   /* 停轮后丢弃运动期间的在途帧 */
#define CP2_QUIET_DELTA_TICKS           2
#define CP2_MOVE_LIMIT_MM               220    /* 单次位移上限，到达后直接按当前位置补偿抓取不急停 */
#define CP2_PATH_LIMIT_MM               320    /* 往返累计里程上限，到达后直接抓取不急停 */
#define CP2_VIS_JOG_SPEED               270    /* 原 380 -> 270（实效 PWM 500，干脆破静摩擦且不冲过） */
#define CP2_MOVE_FAST_SPEED             330    /* 原 460 -> 330（实效 PWM 610，跨槽稳快） */
#define CP2_JOG_MIN_MS                  100U   /* 覆盖斜坡爬升时间 */
#define CP2_JOG_MAX_MS                  380U   /* 单步最大时长 */
#define CP2_JOG_MAX_MM                  55     /* 单步最大挪车距离 */
#define CP2_MAX_JOGS                    14U
#define CP2_MAX_NO_PROGRESS             5U

/* 抓取半径是沿车体正侧方向的距离。补偿时按直角三角形求实际臂展。 */
#define CP2_PICK_RADIUS_CAR1_MM         335.0f
#define CP2_PICK_RADIUS_CAR2_MM         375.0f
#define CP2_PICK_YAW_OFF_CAR1_DEG       0.0f
#define CP2_PICK_YAW_OFF_CAR2_DEG       0.0f
#define CP2_PICK_MAX_YAW_DEG            8.5f
#define CP2_PICK_GRASP_Z_MM             ARM_PICK_GRASP_Z_MM

/* 直线挪车贴线与可选侧移参数（line_drv.c 引用） */
#define CP2_ALIGN_LINE_KP               6      /* 前进挪车柔和贴线增益 */
#define CP2_ALIGN_LINE_MAX              90
#define CP2_STRAFE_IN_MS                0U     /* 兼容保留 */
#define CP2_STRAFE_PWM                  420    /* 兼容保留 */

#endif /* __APP_CONFIG_H__ */
