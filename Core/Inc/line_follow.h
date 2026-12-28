/**
  ******************************************************************************
  * @file    line_follow.h
  * @brief   STM32F407 麦轮循迹控制（USART6 电机驱动 + 三轮自标定里程计 + 8路全亮发车）
  ******************************************************************************
  * 确定性设计三大核心（解决每次运行结果不一致）：
  *   1. 起点基准统一：车头 8-LP 压在起点框前横黑边上（8 路全亮 0xFF）静止 1.5s 后直行脱离，
  *      在脱离黑边瞬间把里程与航向清零，确保每次发车位姿误差 < ±2 mm；
  *   2. 三轮编码器自标定里程计（USART6 后台零阻塞接收 $MAll，跳过损坏 M3）：
  *      自动锁定 M1/M2/M4 正反极性，经 CP1->CP2(1261mm) 实时自标定 脉冲/mm 标尺，
  *      所有弯道转角(d_left-d_right)与门控距离均以真实毫米/角度判据驱动，不受电量波动影响；
  *   3. 软件稳速积分微调：基于真实实测车速(mm/s)自动补偿电池电压压降（±120‰）。
  ******************************************************************************
  */

#ifndef __LINE_FOLLOW_H__
#define __LINE_FOLLOW_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "chassis_pins.h"
#include "line_sensor.h"

/* ============================ 1. 控制节拍与起点框 8 路全亮发车门控 ============================ */
#define TRACK_LOOP_MS               10U    /* 控制周期 10 ms (100 Hz) */
#define TRACK_STARTUP_WAIT_MS       200U   /* 快速起步静等 0.2 s（上电无感启动） */
#define TRACK_ARM_ALLBLACK_FRAMES   3U     /* 压在起点框前黑边上连续 8 路全亮(0xFF) 30 ms 后发车 */
#define TRACK_LEAVE_BOX_SPEED       680    /* 脱离起点框边线直行速度 (‰) */
#define TRACK_LEAVE_BOX_SINGLE_CNT  3U     /* 连续 3 帧(30 ms) 见到单线即认为完全脱离起点框边线 */
#define TRACK_LEAVE_BOX_MAX_MS      800U   /* 脱离起点框最大保护时长（适配 2x 载重起步） */

/* ============================ 2. 重载大惯量阻尼 PD + 堵转破静摩擦 + 18650 安全保护 ============================ */
/* 驱动板死区 1320 + HW_MAX=1250（实际 H 桥 1320~2570/3600，最高 71.4%，破静摩擦同时消除重载摆头） */
#define TRACK_BASE_SPEED            560    /* 普通段重载稳态巡航 (‰ -> H 桥 56.1%，稳且不摇摆) */
#define TRACK_APPROACH_SPEED        360    /* 进杠/铝架慢速居中对正 (‰ -> H 桥 49.2%，配合堵转助力绝不趴窝) */
#define TRACK_CENTER_SPEED          480    /* 中间直道稳态巡航 (‰ -> H 桥 53.3%) */
#define TRACK_EXIT_TURN_SPEED       460    /* 末岔口按 CP2->CP3 同向切锁线进入放料区 2 稳态速度 (‰) */
#define TRACK_TARGET_SPEED_MMS      400    /* 普通段编码器稳速目标 (mm/s，仅在 CP2 自标定后启用) */
#define TRACK_APPROACH_TARGET_MMS   230    /* 进杠/铝架对正稳速目标 (mm/s) */
#define TRACK_CENTER_TARGET_MMS     330    /* 中间直道编码器稳速目标 (mm/s) */
#define TRACK_VEL_TRIM_MIN          (-80)  /* 软件稳速补偿下限 (‰) */
#define TRACK_VEL_TRIM_MAX          90     /* 软件稳速补偿上限 (‰，自动补偿普通 18650 电量压降) */

#define TRACK_TURN_SLOWDOWN         460    /* 急弯降速量 (‰，仅在转向负荷 >25% 时线性介入，直道不顿挫) */
#define TRACK_VX_MIN                200    /* 急弯前进速度下限 (‰)，防止重载车在弯中失速趴窝 */
#define TRACK_TURN_MAX              900    /* 旋转分量 Wz 限幅 (‰) */

/* 重载强力内侧反转 + 30 ms 过零消能保护（防普通 18650 过流触发保护板 & 保护 H 桥） */
#define TRACK_REV_DEADTIME_TICKS    3U
#define TRACK_INNER_MIN_SPEED       (-520)
#define TRACK_OUTER_MAX_SPEED       1000
#define TRACK_LOST_OUTER_SPEED      700
#define TRACK_LOST_INNER_REV        480
#define TRACK_LOST_STOP_MS          2500U  /* 连续全白丢线超 2.5 s 自动停轮保护 */

/* 编码器闭环堵转破静摩擦助力（仅当有驱动指令但车轮实际未转时阶梯补力，一动即撤，兼顾破静摩擦与 18650 安全） */
#define TRACK_STALL_CMD_MIN         180    /* 触发堵转监测的最小单轮指令 (‰) */
#define TRACK_STALL_TICKS_THRESH    3      /* 新 $MAll 帧三轮脉冲绝对值和 <=3 视为物理未动 */
#define TRACK_STALL_MOVE_THRESH     6      /* 三轮脉冲绝对值和 >=6 视为已破静摩擦正常滚动 */
#define TRACK_STALL_DETECT_MS       80U    /* 持续未动 >=80 ms 启动阶梯破静摩擦助力 */
#define TRACK_STALL_STEP_MS         40U    /* 每 40 ms 阶梯抬升一次助力 */
#define TRACK_STALL_BOOST_STEP      45     /* 每次阶梯助力增量 (‰) */
#define TRACK_STALL_BOOST_MAX       220    /* 破静摩擦助力上限 (‰，防普通 18650 过流) */
#define TRACK_STALL_INNER_LIM       640    /* 仅在堵转破静摩擦瞬间允许内侧反转下探至 -640‰ */
#define TRACK_STALL_RELIEF_MS       1500U  /* 连续堵转超 1.5 s 自动降力泄压，防止机械卡死烧机或触发电池保护 */

/* 重载大惯量“宽软直道区 + 强物理角速度阻尼”双态 PD（根治车重 2x 导致的欠阻尼左右大摆动！） */
#define TRACK_ERROR_DEADZONE        3      /* 死区 ±3：过滤 50mm 单线边缘 1 路灯闪烁，消除直道抽动 */
#define TRACK_APPROACH_DEADZONE     3      /* 进杠段同样保持 ±3，平顺贴线进杠 */
#define TRACK_PID_SOFT_THRESH       16     /* 展宽直道柔和区至 |err|<=16，杜绝 ±15 处增益陡跳激发极限环摇摆 */
#define TRACK_PID_KP_SMALL          10     /* 直道柔和比例增益，匹配 2x 转动惯量不过冲 */
#define TRACK_APPROACH_KP_SMALL     11     /* 进杠稳态微调增益，不把车身晃歪 */
#define TRACK_PID_KP                26     /* 弯道区(|err|>16)转向增益：满偏仍可输出 >600‰ 强转向 */
#define TRACK_PID_KD_STRAIGHT       16     /* 直道适度微分提前回正 */
#define TRACK_PID_KD                24     /* 弯道微分抑制大惯量甩尾 */
#define TRACK_PID_ERR_FILT_STRAIGHT 30     /* 直道误差低通 30%（滤除量化阶跃） */
#define TRACK_PID_ERR_FILT_NUM      55     /* 弯道误差低通 55%（响应快） */
#define TRACK_PID_ERR_FILT_DEN      100
#define TRACK_PID_OUT_FILT_STRAIGHT 32     /* 直道输出低通 32%（丝滑无摆头） */
#define TRACK_PID_OUT_FILT_NUM      68     /* 弯道输出低通 68%（保留锐利过弯） */
#define TRACK_PID_OUT_FILT_DEN      100
#define TRACK_YAW_DAMP_GAIN         38     /* 大惯量物理角速度强阻尼（由真实编码器轮差计算，零噪声刹住左右摆动！） */
#define TRACK_YAW_DAMP_MAX          280    /* 物理角速度阻尼限幅 (‰) */
#define TRACK_SPEED_SLEW            55     /* 平顺加速斜坡 55‰/10ms（降低大惯量顿挫与 18650 浪涌） */
#define TRACK_EXIT_SETTLE_SLEW      80     /* 出口右切稳态段加速斜坡 */
#define TRACK_DECEL_SLEW_MULT       2      /* 减速收油斜坡倍率(2x)，弯道响应依然迅速且护板 */

/* V2 停站后从静止脱杠。复用起点起步目标和原电机保护，不在全亮处反复起步。 */
#define TRACK_DEPART_START_SPEED   TRACK_LEAVE_BOX_SPEED
#define TRACK_DEPART_ROLL_SPEED    TRACK_BASE_SPEED
#define TRACK_DEPART_START_MS      250U
#define TRACK_DEPART_LIMIT_MS      900U
#define TRACK_DEPART_SINGLE_FRAMES 2U

/* 工作点 V2。仅 CP1~4 生效，速度为开环基准指令，非 mm/s。 */
#define TRACK_WORK_APPROACH_SPEED  300
#define TRACK_WORK_FINE_SPEED      240
#define TRACK_WORK_CAPTURE_SPEED   200
#define TRACK_WORK_PRE_SLOW_MM     200
#define TRACK_WORK_VOTE_MS         100U  /* 首次全亮起，最多等待两帧 */
#define TRACK_WORK_FORK_GUARD_MS   100U  /* 持续多簇后重新建立单线 */
/* V3 第一站前允许短时纠偏；持续同向大偏差单独锁停。 */
#define TRACK_CP1_BIAS_ERR          15
#define TRACK_CP1_BIAS_LIMIT_MS     400U
#define TRACK_WORK_CP1_LIMIT_MS    3200U /* 脱离起点后 */
#define TRACK_WORK_TURN_LIMIT_MS   9000U /* CP1 离站至 90° 转弯完成（左转/右转均可） */
#define TRACK_WORK_CP2_LIMIT_MS    9500U /* 确认 90° 转弯（左/右）后 */
#define TRACK_WORK_CP3_LIMIT_MS    11000U /* CP2 离站后，含 90° 转弯（左/右）和 Y 口 */
#define TRACK_WORK_CP4_LIMIT_MS    6500U /* 左/右切锁线并进入放料直道后 */
#define TRACK_WORK_CP3_CENTER_MM   1071
#define TRACK_WORK_CP3_LIMIT_MM    1370
#define TRACK_WORK_FINE_DELAY_MS   450U  /* 缺少可靠位置标尺的直道暂用时间分段 */

typedef enum {
  WORK_DISABLED, WORK_APPROACH, WORK_ARMED, WORK_CAPTURE,
  WORK_BRAKING, WORK_STOPPED, WORK_MISSED
} WorkPoint_State_t;

/* 横杠停车再起步直行清杠参数 */
#define TRACK_BAR_HOLD_SPEED        420
#define TRACK_BAR_HOLD_MAX_MS       380U

/* ============================ 3. 三轮自标定里程计与地图毫米级门控 ============================ */
#define TRACK_ROUTE_ENABLE          1U     /* 1=启用全赛道拓扑+里程计状态机，0=纯居中循迹 */
#define TRACK_ENABLE_POST_CP2       0U     /* 0=仅编译CP1/CP2(满足Keil 32KB限制)，后续接通CP3/CP4改为1U */
#define TRACK_ROUTE_CAR_ID          1U     /* 1=小车1(CP1左扫/CP2右抓/放料区1), 2=小车2(放料区2) */
#define TRACK_START_CHECKPOINT      0U     /* 正常为 0；单独调试通道②可临时设 3 */

#define TRACK_ODO_REF_MM            1261   /* CAD 精确基准段：CP1 -> CP2 = 1261 mm */
#define TRACK_ODO_DEFAULT_REF_TICKS 5460   /* 默认占位标尺（仅在 CP2 实测自标定 ref_calibrated=1 后用于毫米门控） */
#define TRACK_ODO_MIN_VALID_REF     200    /* 实测 CP1->CP2 >=200 脉冲即启用自标定标尺（兼容各减速比与倍频） */
#define TRACK_ODO_MAX_VALID_REF     20000  /* 实测标尺上限保护，防异常跳变污染标定 */
#define TRACK_ODO_CAL_SIGN_TICKS    25     /* 起步前 ~6mm 更快锁定 M1/M2/M4 正转符号 */
#define TRACK_ODO_GLITCH_LIMIT      1500   /* 单 10ms 周期脉冲跳变异常过滤阈值 */

/* 方案 B：纯传感器四门时空横杠鉴别参数（8/8 全黑实心 + 真实轮距运动门 + 50mm 纵向厚度 + 后沿单线回归，彻底根治重载误停横杠！） */
#define TRACK_CP_CONFIRM_FRAMES     4U     /* 终点停车位框边(0xFF)连续确认帧数 (40 ms，抗 7 路低头误触) */
#define TRACK_CP_COOLDOWN_MS        1000U  /* 时间防重计冷却 */
#define TRACK_CP_COOLDOWN_MM        280    /* 里程防重计冷却：至少前行 280 mm */
#define TRACK_FORK_CONFIRM_FRAMES   2U     /* 连续 2 帧(20 ms)见到双簇(>=2簇)即确认遇到交叉/汇合口开口 */
#define TRACK_FORK_BLANK_MM         120    /* 见到双簇分岔后 120 mm 内屏蔽横杠前沿（滤除汇合口，不误伤红框4） */
#define TRACK_FORK_BLANK_MS         350U   /* 未标定/离线时的双簇分岔屏蔽时长 (350 ms) */
#define TRACK_BAR_PRE_CLEAN_MS      40U    /* 门1：进杠前须有 >=40ms 纯单线(允许轻微偏心，不因偏 10mm 漏认横杠) */
#define TRACK_BAR_EDGE_SYNC_MS      180U   /* 门1b：兼容略斜进杠，仍远低于汇合口长粘连 */
#define TRACK_BAR_RISE_DIFF_MAX_MS  160U   /* 门2：双外沿全白进杠时的上升沿同步上限 (160ms，兼容 <=22° 偏斜) */
#define TRACK_BAR_ALLBLACK_FRAMES   2U     /* 门3a：压杠期间须出现 >=2 帧(20ms) 8 路全黑(0xFF)，既拒绝 7 路毛刺又兼容斜进杠 */
#define TRACK_BAR_MIN_RAW_TICKS     10     /* 门3b：CP2 标定前也强制要求真实前行 >=10 编码器脉冲，杜绝堵转原地误判横杠 */
#define TRACK_BAR_SPAN_MIN_MM       20     /* 门3c：实心 50mm 横杠最小有效纵向厚度 (20mm，兼容略斜进杠且滤阴影) */
#define TRACK_BAR_SPAN_MAX_MM       115    /* 门3c：实心 50mm 横杠最大有效纵向厚度 (115mm，淘汰长粘连交叉口) */
#define TRACK_BAR_SPAN_MIN_MS       50U    /* 门3d(时间兜底)：最小纵向持续时间 (50 ms) */
#define TRACK_BAR_SPAN_MAX_MS       750U   /* 门3d(时间兜底)：适配 2x 重载慢速压杠，防真横杠超时作废 */
#define TRACK_BAR_EXIT_FRAMES       2U     /* 门4：离开后沿须连续 2 帧(20ms)回归单一单线簇（100% 淘汰对称三岔口！） */
#define TRACK_CP_STOP_MS            1000U  /* 检查点横杠(CP1/CP2/CP3/CP3.5/CP4/放料区2)停稳保持 1.0 s */
#define TRACK_CP35_WORK_ID          35U    /* CP3.5 工作点编号（Watch 中 work_id=35 表示 CP3.5 停车节点） */
#define TRACK_CP35_STOP_MS          1000U  /* CP3.5(红框4/出口节点)到点停稳保持 1.0 s */
/* V4e：CP3.5 三岔路交会处 8 灯误判过滤（位置门改为“宽黑事件起点”判定 + 三岔事件隔离窗） */
#define TRACK_CP35_GATE_BACK_MM     40     /* 位置门起点回溯容差：真横杠前沿允许比 1850/2500mm 门早 40 mm（防跨门漏判） */
#define TRACK_CP35_GATE_BACK_MS     150U   /* 编码器离线/未标定时的同项时间容差 (150 ms) */
#define TRACK_CP35_JUNCTION_BLANK_MM 80    /* 三岔/非横杠宽黑事件结束后，再走满 80 mm 干净单线才接受下一次 CP3.5 候选 */
#define TRACK_CP35_JUNCTION_BLANK_MS 250U  /* 编码器离线/未标定时同上（按实际行进时间） */
#define TRACK_CP_BRAKE_DEAD_MS      30U    /* 主动反接刹车前 30 ms 过零消能死区（保护普通 18650 与 H 桥） */
#define TRACK_CP_BRAKE_PULSE_MS     160U   /* 重载闭环点刹最长 160 ms（新 $MAll 测到停稳即切断，绝不倒车） */
#define TRACK_CP_BRAKE_FALLBACK_MS  85U    /* 编码器离线时的开环点刹保护上限 (85 ms) */
#define TRACK_CP_BRAKE_PWM          (-420) /* 闭环反接点刹 (-420‰，叠加死区 1350 后 52.7% 占空比，稳刹 2x 惯量) */
#define TRACK_CP_BRAKE_FALLBACK_PWM (-320) /* 编码器离线时的保守开环点刹力度 */

/* 真实毫米与物理轮差转角门控（d_yaw = d_left - d_right，90°弯 ≈ 471 mm，180°弯 ≈ 942 mm） */
#define TRACK_ODO_CP1_MIN_MM        80     /* 脱离起点框后前行 80 mm 即武装 CP1（实测 CP1 在 ~200mm） */
#define TRACK_ODO_TURN90_YAW_MM     160    /* 90° 弯物理轮差确认阈值（兼容麦轮横向滑移） */
#define TRACK_ODO_YMERGE_MIN_MM     350    /* CP2 后至少前行 350 mm 开始识别 Y 汇合口(663mm)以便尽早切回居中对正 CP3 */
#define TRACK_ODO_POST_YMERGE_MM    100    /* 越过 Y 汇合口 100 mm 即切居中慢速对正 CP3（留足 ~300mm 居中直线） */
#define TRACK_ODO_CP2_TO_CP3_MM     820    /* 未见宽汇合口/漏识别 Y 口时的对正兜底里程 (820mm，留 251mm 居中直道进 CP3) */

/* 中间直道方案专属参数（CP3 之后 ~ CP4/红框4 之前：实时启用 VL53L0X 避障，小于设定值停车、大于设定值继续前进！） */
#define TRACK_ODO_CP3_FORK_CLEAR_MM 280    /* CP3 起步后前 280 mm 过三岔口遇宽线/多簇强制保直，绝不偏入上下通道 */
#define TRACK_ODO_EXIT_SLOW_MM      1600   /* CP3 起步累计行驶 1600 mm 接近出口汇合口与红框 4(CP3.5) 时降速对正 */
#define TRACK_ODO_EXIT_BAR_MIN_MM   1850   /* CP3 起步至少走满 1850 mm（稳过中央铝架与出口三岔汇合口）才认红框 4/CP3.5；按宽黑事件“起点”判定 */
#define TRACK_ODO_EXIT_FALLBACK_MM  2500   /* 红框 4 未被常规门捕获时的兜底到达 CP3.5 里程 (mm)；按宽黑事件“起点”判定，事件中途不触发 */
#define TRACK_ODO_EXIT_YAW_MIN_MM   120    /* CP3.5 切锁线进入放料区 2 最小物理轮差 (~23°，稳甩开另一支) */
#define TRACK_ODO_EXIT_YAW_MAX_MM   260    /* CP3.5 切锁线最大物理轮差 (~50°，防转过头) */
#define TRACK_ODO_EXIT_SETTLE_MM    280    /* 切锁线锁住放料分支后再贴边行 280 mm 完成 90° 弯即切居中寻放料横杠 */
#define TRACK_ODO_PARK_BAR_MIN_MM   150    /* 放料区 2 左弯入库直行 150 mm 后扫到停车位 2 横杠/框边即永久刹停 */

/* 编码器离线时的拓扑/时间兜底参数（仅统计实际行进时间，避障停等不计入；编码器在线但未标定时 CP3.5 仍用默认标尺折算里程） */
#define TRACK_TURN_ACTIVE_WZ        100
#define TRACK_TURN_DECAY_WZ         50
#define TRACK_TURN_DECAY_STEP       25
#define TRACK_TURN90_ACCUM_THRESH   2600
#define TRACK_YMERGE_MIN_MS         900U
#define TRACK_POST_YMERGE_MS        280U
#define TRACK_CP2_TO_CP3_MIN_MS     3600U
#define TRACK_CP3_POST_RTURN_MS     500U
#define TRACK_CP3_SINGLE_ARM_MS     100U
#define TRACK_CP3_FORK_CLEAR_MS     800U
#define TRACK_EXIT_SLOW_MS          4400U
#define TRACK_EXIT_BAR_MIN_MS       5000U
#define TRACK_EXIT_FALLBACK_MS      7200U
#define TRACK_EXIT_TURN_SLEW        100
#define TRACK_EXIT_TURN_L_SPEED     840
#define TRACK_EXIT_TURN_R_SPEED     (-400)
#define TRACK_EXIT_TURN_MIN_MS      260U
#define TRACK_EXIT_TURN_MAX_MS      580U
#define TRACK_EXIT_TURN_TIMEOUT_MS  800U
#define TRACK_EXIT_SETTLE_MS        850U
#define TRACK_PARK_BAR_MIN_MS       450U

/* ============================ 类型定义 ============================ */
typedef enum
{
  TRACK_STATE_WAIT = 0,
  TRACK_STATE_LINE,
  TRACK_STATE_LOST,
  TRACK_STATE_STOPPED,
  TRACK_STATE_NO_LINK = 4
} Track_State_t;

typedef enum
{
  TRACK_MOTION_STOP = 0,
  TRACK_MOTION_STRAIGHT,
  TRACK_MOTION_LEFT,
  TRACK_MOTION_RIGHT
} Track_Motion_t;

typedef enum
{
  TRACK_ROUTE_ARMING = 0,          /* 车头压起点框黑边(8路全亮0xFF)静止等待 1.5s */
  TRACK_ROUTE_LEAVE_START_BOX,     /* 直行脱离起点框黑边至单线，在边沿处清零里程与航向基准 */
  TRACK_ROUTE_START_TO_LTURN,      /* 起点 -> CP1(停1s) -> 监测 90° 转弯完成（左转/右转均可；阶段名沿用旧名） */
  TRACK_ROUTE_TO_CP2,              /* 90° 转弯（左/右）后直行 -> CP2(停1s + 自动标定 1261mm 标尺) */
  TRACK_ROUTE_RTURN_TO_CP3,        /* CP2 起步 -> 90° 转弯(左/右均可，贴自身一侧) + 过 Y 汇合口 -> CP3(停1s) */
  TRACK_ROUTE_CENTER_STRAIGHT,     /* CP3 之后 ~ CP3.5(红框4) 之前：中间直道(仅此段启用 VL53L0X 避障：近停远走!) */
  TRACK_ROUTE_EXIT_TURN_RIGHT,     /* CP3.5 停稳后按 CP2->CP3 同向切锁线(左/右均可)进入放料区 2（阶段名沿用旧名） */
  TRACK_ROUTE_DROPOFF_TO_PARK,     /* 放料区直道：左切/右切锁线任一方向均在此触发 CP4(停1s) */
  TRACK_ROUTE_TO_PARK,             /* 放料区 2 起步 -> 90° 左弯 -> 停车位 2 横杠/框边永久刹停 */
  TRACK_ROUTE_FINISHED             /* 已稳稳刹停在停车位 2 横杠上，全程任务结束锁轮待机 */
} Track_RoutePhase_t;

typedef struct
{
  uint8_t            mask;
  int16_t            error;
  int16_t            turn;
  int16_t            left_speed;
  int16_t            right_speed;
  Track_Motion_t     motion;
  uint8_t            hold_active;
  Track_State_t      state;
  uint32_t           lost_ms;
  uint8_t            link_ok;
  WorkPoint_State_t  work_state;
  uint8_t            work_id;        /* 目标 CP，0 为非工作区 */
  uint8_t            work_fault;     /* 1=CP1 前持续偏离，2=越界，3=接收异常，4=离站未清杠，5=离站期间失联 */
  uint32_t           work_rejects;   /* 全亮候选未通过复核次数 */
  uint8_t            checkpoint_count;
  Track_RoutePhase_t route_phase;
  uint8_t            odo_valid;        /* 1=USART6 三路编码器在线并已锁定正反极性 */
  int32_t            dist_mm;          /* 累计前行里程 (mm) */
  int32_t            ref_ticks;        /* 当前 CP1->CP2(1261mm) 基准脉冲数 */
  int16_t            vel_trim;         /* 软件稳速补偿量 (‰) */
  uint8_t            cp35_passed;      /* 1=已到达 CP3.5（红框4/出口节点）并完成停车 */
  int8_t             exit_dir;         /* CP3.5->CP4 切锁线方向（取 CP2->CP3 转向）：+1=右切锁线, -1=左切锁线, 0=未定 */
} Track_Status_t;

/* ============================ 接口函数 ============================ */
/* CP2 视觉对正前后微移参数与接口（仅 CP2 停稳后由 mission.c 授权调用） */
#define TRACK_CP2_ALIGN_MAX_MM      220    /* 单侧最大允许前后微移行程 (mm) */
#define TRACK_CP2_ALIGN_MAX_PWM     360    /* 前后对正最大驱动指令 (‰) */
#define TRACK_CP2_ALIGN_LINE_KP     6      /* 前进对正时柔和贴线纠偏增益 */
#define TRACK_CP2_ALIGN_LINE_MAX    90     /* 前进贴线最大转向分量 (‰) */

extern volatile uint8_t g_station_wait,g_launch_requalifying;
extern volatile uint32_t g_launch_requalify_ms;
extern volatile uint8_t g_cp2_align_active;
extern volatile int32_t g_cp2_align_mm;
uint8_t Track_ReleaseStation(uint8_t cp);
uint8_t Track_BeginCp2Align(void);
void    Track_SetCp2AlignSpeed(int16_t vx_permille);
void    Track_EndCp2Align(void);
void Track_Init(void);
void Track_Update(void);
void Track_SetEnabled(uint8_t enable);   /* 1=运行循迹, 0=暂停循迹并停稳四轮(供机械臂作业用) */
uint8_t Track_IsEnabled(void);
void Track_SetGateObstacle(uint8_t detected); /* 预留 VL53L0X 避障接口：1=前方检测到铝架/闸杆，立即触发铝架前停 2s */
void Track_MecanumMix(int32_t vx, int32_t vy, int32_t wz,
                      int32_t *fl, int32_t *fr,
                      int32_t *rl, int32_t *rr);
const Track_Status_t *Track_GetStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* __LINE_FOLLOW_H__ */
